#include <Arduino.h>
#include <LogOutput.h>
#include <MD5Builder.h>
#include <OtaApServer.h>
#include <OtaHttp.h>
#include <OtaImage.h>
#include <errno.h>
#include <lwip/sockets.h>

#include <atomic>

#include "esp_image_format.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"

// See OtaApServer.h for the design. Timeouts here bound how long one client can
// hold a worker; none of them can stall the listener.
namespace {
constexpr uint16_t k_port = 80;
constexpr uint32_t k_listen_tick_ms = 250;     // select() period: stop-flag latency
constexpr uint32_t k_request_timeout_ms = 5000; // whole request header must arrive within this
constexpr uint32_t k_socket_timeout_ms = 1000;  // per recv()/send() call; loops re-check stop/stall
// The axis aborts after 10 s without data (ESP32OTAPull.h); don't hold the
// worker longer than that on a client that stopped reading.
constexpr uint32_t k_send_stall_ms = 10000;
constexpr uint32_t k_drain_timeout_ms = 2000;
// One TCP segment's worth per send(); lwIP copies it out of the mapping.
constexpr size_t k_send_slice = 1436;
constexpr uint32_t k_listener_stack = 6144;  // esp_image_verify + MD5 run here
constexpr uint32_t k_worker_stack = 4096;
constexpr UBaseType_t k_task_priority = 2;
constexpr BaseType_t k_task_core = 1;

// Per-axis accounting; only the most recent transfer of an axis counts
// (OtaAp::AxisCounters, natively tested), so a stale worker of an earlier
// attempt can't fail or complete the current one.
OtaAp::AxisCounters s_axes[OtaHttp::k_max_axis];
std::atomic<uint8_t> s_allowed_mask{0};
std::atomic<uint8_t> s_force_mask{0};
std::atomic<uint32_t> s_last_request_ms{0};

std::atomic<bool> s_stop{false};
std::atomic<bool> s_listener_alive{false};
std::atomic<bool> s_listening{false};
std::atomic<bool> s_failed{false};
std::atomic<uint8_t> s_workers{0};
uint8_t s_max_workers = 4;
const char *s_error = "";
const char *s_version = "";
const char *s_board = "";
char s_host[24] = "192.168.4.1";

std::atomic<OtaApServer::ImageState> s_image_state{OtaApServer::ImageState::None};
OtaApServer::ImageInfo s_image;
esp_partition_mmap_handle_t s_mmap_handle = 0;
char s_image_error[48] = "";

void set_timeouts(int fd) {
    timeval tv;
    tv.tv_sec = k_socket_timeout_ms / 1000;
    tv.tv_usec = (k_socket_timeout_ms % 1000) * 1000;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
}

bool would_block(void) {
    return errno == EAGAIN || errno == EWOULDBLOCK;
}

// Progress sink of one firmware.bin transfer: writes only while it is the
// axis' current transfer.
struct Progress {
        OtaAp::AxisCounters *counters;
        uint32_t generation;
};

// Sends all of buf; false on error, stop request or a stall.
bool send_all(int fd, const uint8_t *buf, size_t len, const Progress *progress) {
    size_t off = 0;
    uint32_t t_progress = millis();
    while (off < len) {
        if (s_stop) return false;
        size_t chunk = len - off;
        if (chunk > k_send_slice) chunk = k_send_slice;
        int n = send(fd, buf + off, chunk, 0);
        if (n > 0) {
            off += (size_t)n;
            t_progress = millis();
            if (progress) progress->counters->progress(progress->generation, (uint32_t)off);
        } else if (n < 0 && would_block()) {
            if (millis() - t_progress > k_send_stall_ms) return false;
        } else {
            return false;
        }
    }
    return true;
}

bool send_text(int fd, const char *text, size_t len) {
    return send_all(fd, reinterpret_cast<const uint8_t *>(text), len, nullptr);
}

void send_status(int fd, int status) {
    char body[48];
    int body_len = snprintf(body, sizeof(body), "%d %s\n", status, OtaHttp::status_text(status));
    char header[OtaHttp::k_header_max_len];
    size_t hlen = OtaHttp::build_response_header(header, sizeof(header), status, "text/plain", (uint32_t)body_len);
    if (hlen && send_text(fd, header, hlen)) send_text(fd, body, (size_t)body_len);
}

// Half-close, then read until the client closes. Closing a socket with unread
// data makes lwIP send a RST, which can make the client drop response bytes
// it has not read yet; this way the client sees a clean FIN after the body.
void graceful_close(int fd) {
    shutdown(fd, SHUT_WR);
    if (!s_stop) {
        char scratch[64];
        uint32_t t0 = millis();
        while (millis() - t0 < k_drain_timeout_ms) {
            int n = recv(fd, scratch, sizeof(scratch), 0);
            if (n == 0) break;
            if (n < 0 && !would_block()) break;
        }
    }
    close(fd);
}

void handle_client(int fd) {
    char req[OtaHttp::k_max_request_len + 1];
    size_t got = 0;
    int header_end = -1;
    uint32_t t0 = millis();
    while (got < OtaHttp::k_max_request_len && !s_stop && (millis() - t0) < k_request_timeout_ms) {
        int n = recv(fd, req + got, OtaHttp::k_max_request_len - got, 0);
        if (n > 0) {
            got += (size_t)n;
            header_end = OtaHttp::find_header_end(req, got);
            if (header_end >= 0) break;
        } else if (n < 0 && would_block()) {
            continue;
        } else {
            break;  // closed or error
        }
    }
    if (got == 0) return;
    req[got] = '\0';
    s_last_request_ms = millis() | 1;  // 0 means "never"
    OtaHttp::Request r = OtaHttp::parse_request_line(req, got);
    if (header_end < 0) r.route = OtaHttp::Route::BadRequest;

    switch (r.route) {
        case OtaHttp::Route::BadRequest: send_status(fd, 400); return;
        case OtaHttp::Route::MethodNotAllowed: send_status(fd, 405); return;
        case OtaHttp::Route::NotFound: send_status(fd, 404); return;
        default: break;
    }
    uint8_t bit = (uint8_t)(1u << (r.axis - 1));
    if (!(s_allowed_mask & bit)) {
        OtaApServer::log_line("OTA AP: HTTP 403 for axis %u (not in this session)", (unsigned)r.axis);
        send_status(fd, 403);
        return;
    }
    OtaAp::AxisCounters &c = s_axes[r.axis - 1];
    char header[OtaHttp::k_header_max_len];

    if (r.route == OtaHttp::Route::InfoJson) {
        char json[OtaHttp::k_json_max_len];
        bool force = (s_force_mask & bit) != 0;
        size_t jlen = OtaHttp::build_info_json(json, sizeof(json), s_board, s_version, s_image.md5, s_host, r.axis, force);
        size_t hlen = jlen ? OtaHttp::build_response_header(header, sizeof(header), 200, "application/json", (uint32_t)jlen) : 0;
        if (!hlen) {
            send_status(fd, 503);
            return;
        }
        if (send_text(fd, header, hlen) && (r.head || send_text(fd, json, jlen))) {
            if (!r.head) c.json_served();
        }
        OtaApServer::log_line("OTA AP: axis %u fetched update_info.json (Version \"%s\")", (unsigned)r.axis, force ? "" : s_version);
        return;
    }

    // Route::Firmware
    size_t hlen = OtaHttp::build_response_header(header, sizeof(header), 200, "application/octet-stream", s_image.len);
    if (r.head) {
        send_text(fd, header, hlen);
        return;
    }
    Progress progress = {&c, c.begin_transfer()};
    OtaApServer::log_line("OTA AP: axis %u downloading firmware.bin (%lu B, %u worker(s) busy)", (unsigned)r.axis,
                          (unsigned long)s_image.len, (unsigned)s_workers.load());
    bool ok = send_text(fd, header, hlen) && send_all(fd, s_image.data, s_image.len, &progress);
    bool current = c.end_transfer(progress.generation, ok);
    if (!ok) {
        OtaApServer::log_line("OTA AP: axis %u download ended early at %lu/%lu B%s%s", (unsigned)r.axis, (unsigned long)c.bytes_sent.load(),
                          (unsigned long)s_image.len, s_stop ? " (session stopped)" : "",
                          current ? "" : " (an older transfer, ignored)");
    }
}

void worker_task(void *arg) {
    int fd = (int)(intptr_t)arg;
    handle_client(fd);
    graceful_close(fd);
    s_workers--;
    vTaskDelete(nullptr);
}

void set_image_error(const char *fmt, int code) {
    snprintf(s_image_error, sizeof(s_image_error), fmt, code);
    s_error = s_image_error;
}

// Verify, measure, map and hash the running image. Once per uptime: the
// running image cannot change without a reboot.
bool prepare_image(void) {
    if (s_image_state == OtaApServer::ImageState::Ready) return true;
    s_image_state = OtaApServer::ImageState::Preparing;
    uint32_t t0 = millis();
    const esp_partition_t *part = esp_ota_get_running_partition();
    if (!part) {
        set_image_error("no running partition", 0);
        return false;
    }
    esp_partition_pos_t pos = {.offset = part->address, .size = part->size};
    esp_image_metadata_t meta = {};
    esp_err_t err = esp_image_verify(ESP_IMAGE_VERIFY_SILENT, &pos, &meta);
    if (err != ESP_OK) {
        set_image_error("image verify failed (0x%x)", err);
        return false;
    }
    uint32_t len = meta.image_len;
    if (len == 0 || len > part->size) {
        set_image_error("bad image length %d", (int)len);
        return false;
    }
    const void *ptr = nullptr;
    err = esp_partition_mmap(part, 0, len, ESP_PARTITION_MMAP_DATA, &ptr, &s_mmap_handle);
    if (err != ESP_OK || !ptr) {
        set_image_error("mmap failed (0x%x)", err);
        return false;
    }
    // Cross-check IDF's length against our own header walk (OtaImage.h, the
    // code the native test runs on the real firmware.bin).
    uint32_t parsed = 0;
    if (!OtaImage::compute_length(static_cast<const uint8_t *>(ptr), len, parsed) || parsed != len) {
        esp_partition_munmap(s_mmap_handle);
        s_mmap_handle = 0;
        set_image_error("length mismatch, parsed %d", (int)parsed);
        return false;
    }
    MD5Builder md5;
    md5.begin();
    const uint8_t *data = static_cast<const uint8_t *>(ptr);
    for (uint32_t off = 0; off < len;) {
        uint32_t n = len - off;
        if (n > 32768) n = 32768;
        md5.add(data + off, n);
        off += n;
        vTaskDelay(1);  // be nice to core 1's other tasks; ~40 slices
    }
    md5.calculate();
    md5.getChars(s_image.md5);
    s_image.data = data;
    s_image.len = len;
    strncpy(s_image.label, part->label, sizeof(s_image.label) - 1);
    s_image.prep_ms = millis() - t0;
    s_image_state = OtaApServer::ImageState::Ready;
    OtaApServer::log_line("OTA AP: serving %s, %lu B, MD5 %s (verified in %lu ms)", s_image.label, (unsigned long)len, s_image.md5,
                      (unsigned long)s_image.prep_ms);
    return true;
}

void listener_task(void *) {
    int lfd = -1;
    if (!prepare_image()) {
        s_image_state = OtaApServer::ImageState::Failed;
        goto out;
    }
    lfd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (lfd < 0) {
        s_error = "socket() failed";
        goto out;
    }
    {
        int one = 1;
        // A previous session's port may still be in TIME_WAIT.
        setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(k_port);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(lfd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0 || listen(lfd, 4) != 0) {
            s_error = "bind/listen :80 failed";
            goto out;
        }
    }
    s_listening = true;
    while (!s_stop) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(lfd, &rfds);
        timeval tv = {.tv_sec = 0, .tv_usec = (suseconds_t)(k_listen_tick_ms * 1000)};
        if (select(lfd + 1, &rfds, nullptr, nullptr, &tv) <= 0) continue;
        int cfd = accept(lfd, nullptr, nullptr);
        if (cfd < 0) continue;
        set_timeouts(cfd);
        if (s_workers >= s_max_workers) {
            // All workers busy: close right away. Answering here could block
            // the listener on a client that does not read; the axis sees
            // HTTP_FAILED and goes back to idle on its old image.
            OtaApServer::log_line("OTA AP: %u connections busy, refusing another", (unsigned)s_max_workers);
            close(cfd);
            continue;
        }
        s_workers++;
        if (xTaskCreatePinnedToCore(worker_task, "OtaHttpW", k_worker_stack, (void *)(intptr_t)cfd, k_task_priority, nullptr,
                                    k_task_core) != pdPASS) {
            s_workers--;
            close(cfd);
        }
    }
out:
    if (lfd >= 0) close(lfd);
    if (!s_listening && !s_stop) s_failed = true;
    s_listening = false;
    s_listener_alive = false;
    vTaskDelete(nullptr);
}
}  // namespace

namespace OtaApServer {

bool start(const char *version, const char *board, uint8_t max_workers) {
    if (is_running()) return false;
    s_version = version;
    s_board = board;
    s_max_workers = max_workers ? max_workers : 1;
    s_error = "";
    s_stop = false;
    s_failed = false;
    s_listening = false;
    s_last_request_ms = 0;
    disallow_all();
    s_listener_alive = true;
    if (xTaskCreatePinnedToCore(listener_task, "OtaHttpL", k_listener_stack, nullptr, k_task_priority, nullptr, k_task_core) != pdPASS) {
        s_listener_alive = false;
        s_failed = true;
        s_error = "task create failed";
        return false;
    }
    return true;
}

void request_stop(void) {
    s_stop = true;
    disallow_all();
}

bool is_running(void) {
    return s_listener_alive || s_workers > 0;
}

bool is_listening(void) {
    return s_listening;
}

bool has_failed(void) {
    return s_failed;
}

const char *error(void) {
    return s_error;
}

ImageState image_state(void) {
    return s_image_state;
}

const ImageInfo &image(void) {
    return s_image;
}

void set_host(const char *host) {
    strncpy(s_host, host, sizeof(s_host) - 1);
    s_host[sizeof(s_host) - 1] = '\0';
}

void allow_axis(uint8_t axis, bool force) {
    if (axis < 1 || axis > OtaHttp::k_max_axis) return;
    uint8_t bit = (uint8_t)(1u << (axis - 1));
    if (force) {
        s_force_mask |= bit;
    } else {
        s_force_mask &= (uint8_t)~bit;
    }
    s_allowed_mask |= bit;
}

void disallow_all(void) {
    s_allowed_mask = 0;
    s_force_mask = 0;
}

void reset_axis(uint8_t axis) {
    if (axis < 1 || axis > OtaHttp::k_max_axis) return;
    s_axes[axis - 1].reset();
}

void observe(uint8_t axis, OtaAp::AxisObservation &obs) {
    if (axis < 1 || axis > OtaHttp::k_max_axis) return;
    OtaAp::observe_counters(s_axes[axis - 1], obs.json_hits, obs.bin_requests, obs.bin_aborts, obs.bin_complete, obs.bytes_sent);
}

uint32_t last_request_ms(void) {
    return s_last_request_ms;
}

}  // namespace OtaApServer
