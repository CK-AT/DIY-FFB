// Plan 31 phase 1: the gateway's OTA access point, pure parts.
//  - OtaImage: image length from the headers, checked on the real firmware.bin
//  - OtaHttp:  request parsing/routing, update_info.json (round-tripped through
//              ArduinoJson with ESP32OTAPull's exact lookups), response headers
//  - OtaAp:    channel pick, credentials, per-axis state machine, session
//              timeouts, UART0 debug command
#include <ArduinoJson.h>
#include <unity.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "OtaApLogic.h"
#include "OtaHttp.h"
#include "OtaImage.h"

using namespace OtaAp;

void setUp(void) {}
void tearDown(void) {}

// ---- OtaImage -----------------------------------------------------------------

namespace {
void put32(std::vector<uint8_t> &v, size_t off, uint32_t x) {
    v[off] = x & 0xFF;
    v[off + 1] = (x >> 8) & 0xFF;
    v[off + 2] = (x >> 16) & 0xFF;
    v[off + 3] = (x >> 24) & 0xFF;
}

// Synthetic image: header + segments of the given lengths + padding/checksum (+hash).
std::vector<uint8_t> make_image(const std::vector<uint32_t> &segs, bool hash, size_t &expected_len) {
    size_t len = 24;
    for (uint32_t s : segs) len += 8 + s;
    len = (len + 1 + 15) & ~(size_t)15;
    if (hash) len += 32;
    expected_len = len;
    std::vector<uint8_t> v(len + 100, 0xAB);  // trailing bytes: the rest of the slot
    v[0] = 0xE9;
    v[1] = (uint8_t)segs.size();
    v[23] = hash ? 1 : 0;
    size_t pos = 24;
    for (uint32_t s : segs) {
        put32(v, pos, 0x3C000000);
        put32(v, pos + 4, s);
        pos += 8 + s;
    }
    return v;
}
}  // namespace

void test_image_length_synthetic(void) {
    size_t expected;
    auto img = make_image({100, 4096, 7}, true, expected);
    uint32_t len = 0;
    TEST_ASSERT_TRUE(OtaImage::compute_length(img.data(), (uint32_t)img.size(), len));
    TEST_ASSERT_EQUAL_UINT32(expected, len);
    TEST_ASSERT_EQUAL_UINT32(0, len % 16);

    img = make_image({100, 4096, 7}, false, expected);
    TEST_ASSERT_TRUE(OtaImage::compute_length(img.data(), (uint32_t)img.size(), len));
    TEST_ASSERT_EQUAL_UINT32(expected, len);
}

void test_image_length_rejects_garbage(void) {
    size_t expected;
    auto img = make_image({100}, true, expected);
    uint32_t len = 0;
    img[0] = 0xFF;  // erased flash
    TEST_ASSERT_FALSE(OtaImage::compute_length(img.data(), (uint32_t)img.size(), len));
    img[0] = 0xE9;
    img[1] = 0;
    TEST_ASSERT_FALSE(OtaImage::compute_length(img.data(), (uint32_t)img.size(), len));
    img[1] = 1;
    put32(img, 24 + 4, 0x7FFFFFFF);  // segment runs past the slot
    TEST_ASSERT_FALSE(OtaImage::compute_length(img.data(), (uint32_t)img.size(), len));
}

// The served length must equal firmware.bin exactly, otherwise the axis' MD5
// (taken from update_info.json = MD5 of the .bin) can't match.
void test_image_length_real_bin(void) {
    const char *paths[] = {"../OTA/firmware_a6-ffb-v10-ck-at.bin", "OTA/firmware_a6-ffb-v10-ck-at.bin"};
    FILE *f = nullptr;
    for (const char *p : paths) {
        f = fopen(p, "rb");
        if (f) break;
    }
    if (!f) TEST_IGNORE_MESSAGE("OTA/firmware_a6-ffb-v10-ck-at.bin not found (build a6-ffb-v10-ck-at first)");
    std::vector<uint8_t> bin;
    uint8_t buf[65536];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) bin.insert(bin.end(), buf, buf + n);
    fclose(f);
    // Simulate the 3.19 MB slot: the image followed by erased flash.
    std::vector<uint8_t> slot = bin;
    slot.resize(0x330000, 0xFF);
    uint32_t len = 0;
    TEST_ASSERT_TRUE(OtaImage::compute_length(slot.data(), (uint32_t)slot.size(), len));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)bin.size(), len);
    TEST_ASSERT_EQUAL_UINT8(1, bin[23]);  // SHA-256 appended, and counted
}

// ---- OtaHttp ------------------------------------------------------------------

void test_http_parse_routes(void) {
    const char r1[] = "GET /a/3/update_info.json HTTP/1.0\r\nHost: 192.168.4.1\r\n\r\n";
    OtaHttp::Request r = OtaHttp::parse_request_line(r1, sizeof(r1) - 1);
    TEST_ASSERT_EQUAL(OtaHttp::Route::InfoJson, r.route);
    TEST_ASSERT_EQUAL_UINT8(3, r.axis);
    TEST_ASSERT_FALSE(r.head);

    const char r2[] = "GET /a/8/firmware.bin HTTP/1.1\r\n\r\n";
    r = OtaHttp::parse_request_line(r2, sizeof(r2) - 1);
    TEST_ASSERT_EQUAL(OtaHttp::Route::Firmware, r.route);
    TEST_ASSERT_EQUAL_UINT8(8, r.axis);

    const char r3[] = "HEAD /a/1/firmware.bin?x=1 HTTP/1.0\r\n\r\n";
    r = OtaHttp::parse_request_line(r3, sizeof(r3) - 1);
    TEST_ASSERT_EQUAL(OtaHttp::Route::Firmware, r.route);
    TEST_ASSERT_TRUE(r.head);
}

void test_http_parse_rejects(void) {
    struct {
            const char *req;
            OtaHttp::Route route;
    } cases[] = {
        {"GET /a/0/firmware.bin HTTP/1.0\r\n\r\n", OtaHttp::Route::NotFound},
        {"GET /a/9/firmware.bin HTTP/1.0\r\n\r\n", OtaHttp::Route::NotFound},
        {"GET /a/12/firmware.bin HTTP/1.0\r\n\r\n", OtaHttp::Route::NotFound},
        {"GET /a/1/firmware.binx HTTP/1.0\r\n\r\n", OtaHttp::Route::NotFound},
        {"GET /a/1/ HTTP/1.0\r\n\r\n", OtaHttp::Route::NotFound},
        {"GET / HTTP/1.0\r\n\r\n", OtaHttp::Route::NotFound},
        {"GET /a/1/../../etc HTTP/1.0\r\n\r\n", OtaHttp::Route::NotFound},
        {"POST /a/1/firmware.bin HTTP/1.0\r\n\r\n", OtaHttp::Route::MethodNotAllowed},
        {"PUT /a/1/firmware.bin HTTP/1.0\r\n\r\n", OtaHttp::Route::MethodNotAllowed},
        {"GET /a/1/firmware.bin\r\n\r\n", OtaHttp::Route::BadRequest},
        {"GET /a/1/firmware.bin FTP/1.0\r\n\r\n", OtaHttp::Route::BadRequest},
        {"garbage", OtaHttp::Route::BadRequest},
        {"", OtaHttp::Route::BadRequest},
    };
    for (auto &c : cases) {
        OtaHttp::Request r = OtaHttp::parse_request_line(c.req, strlen(c.req));
        TEST_ASSERT_EQUAL_MESSAGE(c.route, r.route, c.req);
    }
}

void test_http_header_end(void) {
    const char a[] = "GET / HTTP/1.0\r\nHost: x\r\n\r\nBODY";
    TEST_ASSERT_EQUAL_INT((int)strlen("GET / HTTP/1.0\r\nHost: x\r\n\r\n"), OtaHttp::find_header_end(a, sizeof(a) - 1));
    const char b[] = "GET / HTTP/1.0\r\nHost: x\r\n";
    TEST_ASSERT_EQUAL_INT(-1, OtaHttp::find_header_end(b, sizeof(b) - 1));
    const char c[] = "GET / HTTP/1.0\n\n";
    TEST_ASSERT_EQUAL_INT((int)sizeof(c) - 1, OtaHttp::find_header_end(c, sizeof(c) - 1));
}

// Exactly what ESP32OTAPull::CheckForOTAUpdate reads (ESP32OTAPull.h:363-378).
struct ClientView {
        bool parsed = false;
        int configs = 0;
        std::string board, device, version, config, md5, url;
};

ClientView client_parse(const char *json) {
    ClientView v;
    JsonDocument doc;
    if (deserializeJson(doc, json)) return v;
    v.parsed = true;
    for (auto config : doc["Configurations"].as<JsonArray>()) {
        v.configs++;
        v.board = config["Board"].isNull() ? "" : (const char *)config["Board"];
        v.device = config["Device"].isNull() ? "" : (const char *)config["Device"];
        v.version = config["Version"].isNull() ? "" : (const char *)config["Version"];
        v.config = config["Config"].isNull() ? "" : (const char *)config["Config"];
        v.md5 = config["MD5"].isNull() ? "" : (const char *)config["MD5"];
        v.url = config["URL"].isNull() ? "" : (const char *)config["URL"];
    }
    return v;
}

void test_http_info_json_roundtrip(void) {
    char json[OtaHttp::k_json_max_len];
    size_t n = OtaHttp::build_info_json(json, sizeof(json), "CK-AT_A6_V1.0", "0.4.7", "445357fceffe0cc764f3015946445a7d", "192.168.4.1", 2,
                                        false);
    TEST_ASSERT_TRUE(n > 0);
    TEST_ASSERT_EQUAL_size_t(strlen(json), n);
    ClientView v = client_parse(json);
    TEST_ASSERT_TRUE(v.parsed);
    TEST_ASSERT_EQUAL_INT(1, v.configs);
    TEST_ASSERT_EQUAL_STRING("CK-AT_A6_V1.0", v.board.c_str());
    TEST_ASSERT_EQUAL_STRING("", v.device.c_str());  // omitted = match any device
    TEST_ASSERT_EQUAL_STRING("", v.config.c_str());  // omitted = match any config
    TEST_ASSERT_EQUAL_STRING("0.4.7", v.version.c_str());
    TEST_ASSERT_EQUAL_STRING("445357fceffe0cc764f3015946445a7d", v.md5.c_str());
    TEST_ASSERT_EQUAL_STRING("http://192.168.4.1/a/2/firmware.bin", v.url.c_str());
}

void test_http_info_json_force(void) {
    char json[OtaHttp::k_json_max_len];
    TEST_ASSERT_TRUE(OtaHttp::build_info_json(json, sizeof(json), "CK-AT_A6_V1.0", "0.4.7", "00", "192.168.4.1", 1, true) > 0);
    ClientView v = client_parse(json);
    TEST_ASSERT_TRUE(v.parsed);
    // Empty Version: the client updates unconditionally (CVersion.isEmpty()).
    TEST_ASSERT_EQUAL_STRING("", v.version.c_str());
}

void test_http_info_json_escapes(void) {
    char json[OtaHttp::k_json_max_len];
    TEST_ASSERT_TRUE(OtaHttp::build_info_json(json, sizeof(json), "a\"b\\c", "1.0", "00", "h", 1, false) > 0);
    ClientView v = client_parse(json);
    TEST_ASSERT_TRUE(v.parsed);
    TEST_ASSERT_EQUAL_STRING("a\"b\\c", v.board.c_str());
    char tiny[20];
    TEST_ASSERT_EQUAL_size_t(0, OtaHttp::build_info_json(tiny, sizeof(tiny), "CK-AT_A6_V1.0", "0.4.7", "00", "h", 1, false));
}

void test_http_info_url(void) {
    char url[151];
    TEST_ASSERT_TRUE(OtaHttp::build_info_url(url, sizeof(url), "192.168.4.1", 4) > 0);
    TEST_ASSERT_EQUAL_STRING("http://192.168.4.1/a/4/update_info.json", url);
    // And it routes back to the same axis.
    char req[200];
    snprintf(req, sizeof(req), "GET %s HTTP/1.0\r\n\r\n", url + strlen("http://192.168.4.1"));
    OtaHttp::Request r = OtaHttp::parse_request_line(req, strlen(req));
    TEST_ASSERT_EQUAL(OtaHttp::Route::InfoJson, r.route);
    TEST_ASSERT_EQUAL_UINT8(4, r.axis);
}

// ESP32OTAPull needs HTTP/1.0 + Content-Length and must never see chunking.
void test_http_response_header(void) {
    char h[OtaHttp::k_header_max_len];
    size_t n = OtaHttp::build_response_header(h, sizeof(h), 200, "application/octet-stream", 1264512);
    TEST_ASSERT_TRUE(n > 0);
    std::string s(h, n);
    TEST_ASSERT_EQUAL_INT(0, (int)s.find("HTTP/1.0 200 OK\r\n"));
    TEST_ASSERT_TRUE(s.find("\r\nContent-Length: 1264512\r\n") != std::string::npos);
    TEST_ASSERT_TRUE(s.find("\r\nConnection: close\r\n") != std::string::npos);
    TEST_ASSERT_TRUE(s.find("hunked") == std::string::npos);
    TEST_ASSERT_TRUE(s.find("Transfer-Encoding") == std::string::npos);
    TEST_ASSERT_EQUAL_INT((int)n, OtaHttp::find_header_end(h, n));
    // HTTPClient reads the status from offset 9 up to the next space.
    TEST_ASSERT_EQUAL_STRING("200", s.substr(9, s.find(' ', 9) - 9).c_str());
}

// ---- OtaAp: channel, credentials ----------------------------------------------

void test_pick_channel(void) {
    TEST_ASSERT_EQUAL_UINT8(6, pick_channel(nullptr, 0));  // empty / failed scan
    const uint8_t user_rig[] = {1, 1, 11, 11, 11};          // INetDist/Guest1 today
    TEST_ASSERT_EQUAL_UINT8(6, pick_channel(user_rig, sizeof(user_rig)));
    const uint8_t busy6[] = {6, 6, 7, 5, 11};
    TEST_ASSERT_EQUAL_UINT8(1, pick_channel(busy6, sizeof(busy6)));
    const uint8_t busy1_6[] = {1, 2, 6, 6, 4};  // 4 overlaps 1 and 6
    TEST_ASSERT_EQUAL_UINT8(11, pick_channel(busy1_6, sizeof(busy1_6)));
    const uint8_t all_one_each[] = {1, 6, 11};
    TEST_ASSERT_EQUAL_UINT8(6, pick_channel(all_one_each, sizeof(all_one_each)));  // tie -> 6
    const uint8_t ch13[] = {13, 13, 13, 1, 6};  // 13 overlaps 11 only
    TEST_ASSERT_EQUAL_UINT8(6, pick_channel(ch13, sizeof(ch13)));
}

void test_credentials(void) {
    uint32_t state = 12345;
    auto rnd = [&state]() {
        state = state * 1664525u + 1013904223u;
        return state;
    };
    char pw[k_password_len + 1];
    make_password(pw, rnd);
    TEST_ASSERT_EQUAL_size_t(16, strlen(pw));
    for (char c : std::string(pw)) {
        bool alnum = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9');
        TEST_ASSERT_TRUE(alnum);
    }
    char pw2[k_password_len + 1];
    make_password(pw2, rnd);
    TEST_ASSERT_TRUE(strcmp(pw, pw2) != 0);

    char ssid[33];
    TEST_ASSERT_TRUE(make_ssid(ssid, sizeof(ssid), 1, 0xDEADBEEF) > 0);
    TEST_ASSERT_EQUAL_STRING("DIY-FFB-OTA-1-BEEF", ssid);
    TEST_ASSERT_TRUE(strlen(ssid) <= 32);
}

// ---- OtaAp: per-axis state machine --------------------------------------------

namespace {
void run_steps(AxisRun &run, const AxisObservation &obs, uint32_t now) {
    while (step(run, obs, now)) {
    }
}
}  // namespace

void test_axis_happy_path(void) {
    AxisRun run;
    run.axis = 1;
    AxisObservation obs;
    on_request_sent(run, 1000);
    run_steps(run, obs, 5000);
    TEST_ASSERT_EQUAL(AxisPhase::RequestSent, run.phase);
    obs.json_hits = 1;
    run_steps(run, obs, 9000);
    TEST_ASSERT_EQUAL(AxisPhase::Joined, run.phase);
    obs.json_hits = 2;
    obs.bin_requests = 1;
    obs.bytes_sent = 1436;
    run_steps(run, obs, 9200);
    TEST_ASSERT_EQUAL(AxisPhase::Downloading, run.phase);
    // Slow but steady progress never stalls.
    for (uint32_t t = 9200; t < 40000; t += 1000) {
        obs.bytes_sent += 65000;
        run_steps(run, obs, t);
        TEST_ASSERT_EQUAL(AxisPhase::Downloading, run.phase);
    }
    obs.bin_complete = true;
    run_steps(run, obs, 40000);
    TEST_ASSERT_EQUAL(AxisPhase::DownloadDone, run.phase);
    TEST_ASSERT_EQUAL_UINT32(40000, run.t_done_ms);
    // A stale DeviceInfo from before the reboot (long uptime) is ignored...
    obs.info_seen = true;
    obs.info_rx_ms = 41000;
    obs.info_uptime_s = 3600;
    obs.info_version_match = false;
    run_steps(run, obs, 41000);
    TEST_ASSERT_EQUAL(AxisPhase::DownloadDone, run.phase);
    // ...the one after the reboot confirms.
    obs.info_rx_ms = 47000;
    obs.info_uptime_s = 4;
    obs.info_version_match = true;
    run_steps(run, obs, 47000);
    TEST_ASSERT_EQUAL(AxisPhase::Confirmed, run.phase);
    TEST_ASSERT_TRUE(is_finished(run.phase));
}

void test_axis_join_and_download_in_one_poll(void) {
    AxisRun run;
    AxisObservation obs;
    on_request_sent(run, 0);
    obs.json_hits = 2;
    obs.bin_requests = 1;
    obs.bin_complete = true;
    run_steps(run, obs, 100);
    TEST_ASSERT_EQUAL(AxisPhase::DownloadDone, run.phase);
}

void test_axis_no_join(void) {
    AxisRun run;
    AxisObservation obs;
    on_request_sent(run, 1000);
    run_steps(run, obs, 1000 + k_join_timeout_ms - 1);
    TEST_ASSERT_EQUAL(AxisPhase::RequestSent, run.phase);
    run_steps(run, obs, 1000 + k_join_timeout_ms);
    TEST_ASSERT_EQUAL(AxisPhase::Failed, run.phase);
    TEST_ASSERT_EQUAL_STRING("no_join", run.fail_reason);
}

void test_axis_declined(void) {
    AxisRun run;
    AxisObservation obs;
    on_request_sent(run, 0);
    obs.json_hits = 1;  // equal version: one JSON fetch, then nothing
    run_steps(run, obs, 3000);
    run_steps(run, obs, 3000 + k_declined_timeout_ms);
    TEST_ASSERT_EQUAL(AxisPhase::Failed, run.phase);
    TEST_ASSERT_EQUAL_STRING("declined", run.fail_reason);
}

void test_axis_stalled_and_aborted(void) {
    AxisRun run;
    AxisObservation obs;
    on_request_sent(run, 0);
    obs.json_hits = 2;
    obs.bin_requests = 1;
    obs.bytes_sent = 100000;
    run_steps(run, obs, 5000);
    TEST_ASSERT_EQUAL(AxisPhase::Downloading, run.phase);
    run_steps(run, obs, 5000 + k_stall_timeout_ms - 1);
    TEST_ASSERT_EQUAL(AxisPhase::Downloading, run.phase);
    run_steps(run, obs, 5000 + k_stall_timeout_ms);
    TEST_ASSERT_EQUAL_STRING("stalled", run.fail_reason);

    AxisRun run2;
    AxisObservation obs2;
    on_request_sent(run2, 0);
    obs2.json_hits = 2;
    obs2.bin_requests = 1;
    run_steps(run2, obs2, 5000);
    obs2.bin_aborts = 1;  // client dropped the connection
    run_steps(run2, obs2, 6000);
    TEST_ASSERT_EQUAL(AxisPhase::Failed, run2.phase);
    TEST_ASSERT_EQUAL_STRING("download_aborted", run2.fail_reason);
}

void test_axis_confirm_failures(void) {
    AxisRun run;
    AxisObservation obs;
    on_request_sent(run, 0);
    obs.json_hits = 2;
    obs.bin_requests = 1;
    obs.bin_complete = true;
    run_steps(run, obs, 30000);
    TEST_ASSERT_EQUAL(AxisPhase::DownloadDone, run.phase);
    AxisRun rb = run;
    AxisObservation rb_obs = obs;
    rb_obs.info_seen = true;
    rb_obs.info_rx_ms = 40000;
    rb_obs.info_uptime_s = 8;
    rb_obs.info_rolled_back = true;
    run_steps(rb, rb_obs, 40000);
    TEST_ASSERT_EQUAL_STRING("rolled_back", rb.fail_reason);

    AxisRun old = run;
    AxisObservation old_obs = obs;
    old_obs.info_seen = true;
    old_obs.info_rx_ms = 40000;
    old_obs.info_uptime_s = 8;
    run_steps(old, old_obs, 40000);
    TEST_ASSERT_EQUAL_STRING("old_version", old.fail_reason);

    // DeviceInfo received before the last byte doesn't count.
    AxisRun early = run;
    AxisObservation early_obs = obs;
    early_obs.info_seen = true;
    early_obs.info_rx_ms = 29000;
    early_obs.info_uptime_s = 0;
    early_obs.info_version_match = true;
    run_steps(early, early_obs, 31000);
    TEST_ASSERT_EQUAL(AxisPhase::DownloadDone, early.phase);
    run_steps(early, early_obs, 30000 + k_confirm_timeout_ms);
    TEST_ASSERT_EQUAL_STRING("no_confirm", early.fail_reason);
}

void test_progress_quarter(void) {
    TEST_ASSERT_EQUAL_UINT8(0, progress_quarter(0, 0));
    TEST_ASSERT_EQUAL_UINT8(0, progress_quarter(1, 1264512));
    TEST_ASSERT_EQUAL_UINT8(1, progress_quarter(1264512 / 4, 1264512));
    TEST_ASSERT_EQUAL_UINT8(3, progress_quarter(1264512 - 1, 1264512));
    TEST_ASSERT_EQUAL_UINT8(4, progress_quarter(1264512, 1264512));
}

// ---- OtaAp: session end ---------------------------------------------------------

void test_session_stop(void) {
    SessionObservation s;
    s.t_start_ms = 1000;
    s.t_last_activity_ms = 1000;
    s.now_ms = 1000 + k_idle_timeout_ms - 1;
    TEST_ASSERT_EQUAL(StopReason::None, should_stop(s));
    s.now_ms = 1000 + k_idle_timeout_ms;
    TEST_ASSERT_EQUAL(StopReason::Idle, should_stop(s));
    s.axis_in_progress = true;  // a running axis keeps it up
    TEST_ASSERT_EQUAL(StopReason::None, should_stop(s));
    s.axis_in_progress = false;
    s.queue_empty = false;
    TEST_ASSERT_EQUAL(StopReason::None, should_stop(s));
    s.host_lost = true;
    TEST_ASSERT_EQUAL(StopReason::HostGone, should_stop(s));
    s.host_lost = false;
    s.axis_in_progress = true;
    s.now_ms = 1000 + k_hard_cap_ms;
    TEST_ASSERT_EQUAL(StopReason::HardCap, should_stop(s));
    // millis() wrap
    s = SessionObservation();
    s.t_start_ms = 0xFFFFF000u;
    s.t_last_activity_ms = 0xFFFFF000u;
    s.now_ms = 0x00001000u;
    TEST_ASSERT_EQUAL(StopReason::None, should_stop(s));
}

// ---- OtaAp: status rate (phase 2) -----------------------------------------------

void test_status_rate(void) {
    StatusRate r;
    // Never sent: due at once, even unchanged.
    TEST_ASSERT_TRUE(status_due(r, false, false, 0, 1000));
    status_sent(r, 0, 1000);
    TEST_ASSERT_FALSE(status_due(r, false, false, 0, 1001));
    // A change always goes out at once.
    TEST_ASSERT_TRUE(status_due(r, true, false, 0, 1001));
    // Downloading: bytes moved, but only every k_status_progress_ms.
    TEST_ASSERT_FALSE(status_due(r, false, true, 5000, 1000 + k_status_progress_ms - 1));
    TEST_ASSERT_TRUE(status_due(r, false, true, 5000, 1000 + k_status_progress_ms));
    status_sent(r, 5000, 1500);
    // No byte moved (stall): only the heartbeat.
    TEST_ASSERT_FALSE(status_due(r, false, true, 5000, 1500 + k_status_progress_ms));
    TEST_ASSERT_FALSE(status_due(r, false, true, 5000, 1500 + k_status_heartbeat_ms - 1));
    TEST_ASSERT_TRUE(status_due(r, false, true, 5000, 1500 + k_status_heartbeat_ms));
    // Not downloading: heartbeat only, bytes ignored.
    TEST_ASSERT_FALSE(status_due(r, false, false, 9999, 1500 + k_status_progress_ms));
    // millis() wrap
    StatusRate w;
    status_sent(w, 0, 0xFFFFFF00u);
    TEST_ASSERT_FALSE(status_due(w, false, false, 0, 0xFFFFFF00u + 100));
    TEST_ASSERT_TRUE(status_due(w, false, false, 0, 0xFFFFFF00u + k_status_heartbeat_ms));
}

// A full 1.29 MB download at ~70 KB/s sends ~2 records/s, never a flood.
void test_status_rate_download_budget(void) {
    StatusRate r;
    uint32_t sent = 0;
    uint32_t bytes = 0;
    const uint32_t total = 1285760;
    uint32_t now = 0;
    for (; bytes < total; now += 20) {  // a worker slice every ~20 ms
        bytes += 1436;
        if (bytes > total) bytes = total;
        if (status_due(r, false, true, bytes, now)) {
            status_sent(r, bytes, now);
            sent++;
        }
    }
    uint32_t seconds = now / 1000 + 1;
    TEST_ASSERT_TRUE(sent <= seconds * 2 + 1);
    TEST_ASSERT_TRUE(sent >= seconds);  // and still a live progress bar
}

void test_refusal_text(void) {
    TEST_ASSERT_EQUAL_STRING("gateway's own WiFi OTA is running", refusal_text(k_refused_sta_ota));
    TEST_ASSERT_EQUAL_STRING("previous session still stopping", refusal_text(k_refused_stopping));
    TEST_ASSERT_EQUAL_STRING("odd", refusal_text("odd"));
    TEST_ASSERT_EQUAL_STRING("", refusal_text(nullptr));
    // Every code fits OtaSessionStatus.detail (max_length 20).
    const char *codes[] = {k_refused_sta_ota, k_refused_unconfirmed, k_refused_stopping, k_refused_invalid_axis,
                           k_refused_queue_full, "download_aborted", "usb_host_gone", "relay_failed", "not_running",
                           "host_request"};
    for (const char *c : codes) TEST_ASSERT_TRUE(strlen(c) <= 20);
}

// ---- UART0 console --------------------------------------------------------------

void test_console(void) {
    ConsoleRequest r = parse_console("ota-ap 1");
    TEST_ASSERT_EQUAL(ConsoleCmd::Start, r.cmd);
    TEST_ASSERT_EQUAL_UINT8(0x01, r.axis_mask);
    TEST_ASSERT_FALSE(r.force);

    r = parse_console("  ota-ap 1,3 4 force downgrade\r");
    TEST_ASSERT_EQUAL(ConsoleCmd::Start, r.cmd);
    TEST_ASSERT_EQUAL_UINT8(0x0D, r.axis_mask);
    TEST_ASSERT_TRUE(r.force);
    TEST_ASSERT_TRUE(r.downgrade);

    r = parse_console("ota-ap all");
    TEST_ASSERT_EQUAL(ConsoleCmd::Start, r.cmd);
    TEST_ASSERT_TRUE(r.all);

    TEST_ASSERT_EQUAL(ConsoleCmd::Stop, parse_console("ota-ap stop").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::Status, parse_console("ota-ap status").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::Key, parse_console("ota-ap key").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::Help, parse_console("ota-ap").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::Help, parse_console("ota-ap force").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::Help, parse_console("ota-ap 9").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::Help, parse_console("ota-ap 1 bogus").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::None, parse_console("hello").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::None, parse_console("").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::None, parse_console("ota-apx 1").cmd);
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_image_length_synthetic);
    RUN_TEST(test_image_length_rejects_garbage);
    RUN_TEST(test_image_length_real_bin);
    RUN_TEST(test_http_parse_routes);
    RUN_TEST(test_http_parse_rejects);
    RUN_TEST(test_http_header_end);
    RUN_TEST(test_http_info_json_roundtrip);
    RUN_TEST(test_http_info_json_force);
    RUN_TEST(test_http_info_json_escapes);
    RUN_TEST(test_http_info_url);
    RUN_TEST(test_http_response_header);
    RUN_TEST(test_pick_channel);
    RUN_TEST(test_credentials);
    RUN_TEST(test_axis_happy_path);
    RUN_TEST(test_axis_join_and_download_in_one_poll);
    RUN_TEST(test_axis_no_join);
    RUN_TEST(test_axis_declined);
    RUN_TEST(test_axis_stalled_and_aborted);
    RUN_TEST(test_axis_confirm_failures);
    RUN_TEST(test_progress_quarter);
    RUN_TEST(test_session_stop);
    RUN_TEST(test_status_rate);
    RUN_TEST(test_status_rate_download_budget);
    RUN_TEST(test_refusal_text);
    RUN_TEST(test_console);
    return UNITY_END();
}
