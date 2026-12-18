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

// ---- OtaAp: parallel serving (phase 4) -----------------------------------------

void test_clamp_parallel_and_stations(void) {
    TEST_ASSERT_EQUAL_UINT8(1, clamp_parallel(0));  // a 0.4.8-era request: sequential
    TEST_ASSERT_EQUAL_UINT8(1, clamp_parallel(1));
    TEST_ASSERT_EQUAL_UINT8(2, clamp_parallel(2));
    TEST_ASSERT_EQUAL_UINT8(4, clamp_parallel(4));
    TEST_ASSERT_EQUAL_UINT8(4, clamp_parallel(9));  // never past the HTTP worker limit
    TEST_ASSERT_EQUAL_UINT8(4, clamp_parallel(255));
    // AP stations: the largest batch + slack, more if more are queued, cap 8.
    TEST_ASSERT_EQUAL_UINT8(k_max_parallel + k_station_slack, ap_max_stations(0));
    TEST_ASSERT_EQUAL_UINT8(k_max_parallel + k_station_slack, ap_max_stations(4));
    TEST_ASSERT_EQUAL_UINT8(7, ap_max_stations(7));
    TEST_ASSERT_EQUAL_UINT8(k_max_axes, ap_max_stations(12));
}

void test_batch_slots_and_stagger(void) {
    Batch b;
    TEST_ASSERT_EQUAL_UINT8(1, b.parallel);
    TEST_ASSERT_TRUE(b.may_start(0, 1000));  // first relay of a session: at once
    b.on_relayed(1000);
    TEST_ASSERT_FALSE(b.may_start(1, 1000 + k_stagger_ms));  // slot taken
    b.parallel = 2;
    TEST_ASSERT_FALSE(b.may_start(1, 1000 + k_stagger_ms - 1));  // stagger
    TEST_ASSERT_TRUE(b.may_start(1, 1000 + k_stagger_ms));
    b.on_relayed(1000 + k_stagger_ms);
    TEST_ASSERT_FALSE(b.may_start(2, 1000 + 10 * k_stagger_ms));
    TEST_ASSERT_TRUE(b.may_start(1, 1000 + 2 * k_stagger_ms));
    // millis() wrap
    Batch w;
    w.parallel = 4;
    w.on_relayed(0xFFFFF000u);
    TEST_ASSERT_FALSE(w.may_start(1, 0xFFFFF000u + k_stagger_ms - 1));
    TEST_ASSERT_TRUE(w.may_start(1, 0xFFFFF000u + k_stagger_ms));
}

// Fix requested by the user: a briefly offline axis waits, bounded.
void test_relay_gate_online_wait(void) {
    AxisRun run;
    run.axis = 1;
    TEST_ASSERT_EQUAL(RelayGate::Ready, relay_gate(run, true, 1000));
    TEST_ASSERT_FALSE(run.waiting);
    // Offline when its turn comes: wait, not fail.
    TEST_ASSERT_EQUAL(RelayGate::Wait, relay_gate(run, false, 2000));
    TEST_ASSERT_TRUE(run.waiting && run.offline_now);
    TEST_ASSERT_EQUAL(RelayGate::Wait, relay_gate(run, false, 2000 + k_online_wait_ms - 1));
    // Back within the bound: relay.
    TEST_ASSERT_EQUAL(RelayGate::Ready, relay_gate(run, true, 12000));
    TEST_ASSERT_FALSE(run.offline_now);
    on_request_sent(run, 12000);
    TEST_ASSERT_FALSE(run.waiting);
    // Never back: give up after the bound.
    AxisRun gone;
    TEST_ASSERT_EQUAL(RelayGate::Wait, relay_gate(gone, false, 0));
    TEST_ASSERT_EQUAL(RelayGate::GiveUp, relay_gate(gone, false, k_online_wait_ms));
    // Flickering doesn't restart the clock (only a relay does).
    AxisRun flicker;
    relay_gate(flicker, false, 0);
    relay_gate(flicker, true, 10000);  // back, but e.g. no slot free
    TEST_ASSERT_EQUAL(RelayGate::Wait, relay_gate(flicker, false, 20000));
    TEST_ASSERT_EQUAL(RelayGate::GiveUp, relay_gate(flicker, false, k_online_wait_ms));
    // Relay failures: retried at k_relay_retry_ms, within the same bound.
    AxisRun rf;
    TEST_ASSERT_TRUE(relay_failed_retry(rf, 5000));
    TEST_ASSERT_EQUAL(RelayGate::Wait, relay_gate(rf, true, 5000 + k_relay_retry_ms - 1));
    TEST_ASSERT_EQUAL(RelayGate::Ready, relay_gate(rf, true, 5000 + k_relay_retry_ms));
    TEST_ASSERT_TRUE(relay_failed_retry(rf, 5000 + k_online_wait_ms - 1));
    TEST_ASSERT_FALSE(relay_failed_retry(rf, 5000 + k_online_wait_ms));
    // The waiting code fits OtaSessionStatus.detail.
    TEST_ASSERT_TRUE(strlen(k_detail_waiting_online) <= 20);
}

namespace {
// Simulated rig: what an unchanged 0.4.x axis does after the relay (Plan 31
// §8): joins and fetches the JSON after join_ms, downloads for download_ms,
// reboots and sends DeviceInfo reboot_ms after the last byte. The session loop
// mirrors OtaApSession: step every axis in flight, then serve the queue in
// order through relay_gate + Batch (free slot + stagger).
struct SimAxis {
        uint32_t join_ms = 6000;
        uint32_t download_ms = 18000;
        uint32_t reboot_ms = 6000;
        bool never_joins = false;
        uint32_t offline_from = 0, offline_to = 0;  // off CAN in [from, to)
        bool relayed = false;
        uint32_t t_relay = 0;
        uint32_t t_finished = 0;
        uint32_t gen = 0;
        AxisCounters http;
        AxisRun run;
        AxisObservation info;
        bool online(uint32_t now) const {
            return !(now >= offline_from && now < offline_to);
        }
};

struct SimResult {
        uint32_t total_ms = 0;
        uint8_t max_in_flight = 0;
        uint8_t max_downloading = 0;
        uint32_t min_relay_gap_ms = 0xFFFFFFFFu;
        uint32_t min_done_gap_ms = 0xFFFFFFFFu;  // between consecutive "last byte" (reboot) times
        uint8_t confirmed = 0;
        uint8_t failed = 0;
        std::vector<uint8_t> relay_order;
};

SimResult simulate(std::vector<SimAxis> &axes, uint8_t parallel, bool retry_once = false) {
    SimResult res;
    Batch batch;
    batch.parallel = clamp_parallel(parallel);
    std::vector<uint8_t> queue;
    for (size_t i = 0; i < axes.size(); i++) {
        axes[i].run = AxisRun();
        axes[i].run.axis = (uint8_t)(i + 1);
        queue.push_back((uint8_t)(i + 1));
    }
    uint32_t last_relay = 0, last_done = 0;
    bool any_relay = false, any_done = false;
    for (uint32_t now = 0; now < 600000; now += 50) {
        for (auto &a : axes) {
            if (!a.relayed || !in_flight(a.run)) continue;
            uint32_t since = now - a.t_relay;
            uint8_t k = a.run.axis;
            // The axis' side (HTTP + CAN), as the server's workers would write it.
            if (!a.never_joins && since >= a.join_ms && a.http.json_hits.load() == 0) {
                a.http.json_served();
                a.http.json_served();
            }
            if (!a.never_joins && since >= a.join_ms + 100 && a.http.bin_requests.load() == 0) a.gen = a.http.begin_transfer();
            if (a.http.bin_requests.load() > 0 && a.http.complete_gen.load() == 0) {
                uint32_t t = since - a.join_ms - 100;
                uint64_t bytes = (uint64_t)1285760 * (t > a.download_ms ? a.download_ms : t) / a.download_ms;
                a.http.progress(a.gen, (uint32_t)bytes);
                if (t >= a.download_ms) a.http.end_transfer(a.gen, true);
            }
            if (a.run.phase == AxisPhase::DownloadDone && now - a.run.t_done_ms >= a.reboot_ms && !a.info.info_seen) {
                a.info.info_seen = true;
                a.info.info_rx_ms = now;
                a.info.info_uptime_s = 1;
                a.info.info_version_match = true;
            }
            AxisObservation obs = a.info;
            observe_counters(a.http, obs.json_hits, obs.bin_requests, obs.bin_aborts, obs.bin_complete, obs.bytes_sent);
            while (step(a.run, obs, now)) {
                if (a.run.phase == AxisPhase::DownloadDone) {
                    if (any_done && now - last_done < res.min_done_gap_ms) res.min_done_gap_ms = now - last_done;
                    any_done = true;
                    last_done = now;
                }
            }
            if (is_finished(a.run.phase)) {
                a.t_finished = now;
                if (a.run.phase == AxisPhase::Confirmed) {
                    res.confirmed++;
                } else {
                    res.failed++;
                    if (retry_once) {  // the plugin's retry: a new request, queued again
                        retry_once = false;
                        a.never_joins = false;
                        a.run = AxisRun();
                        a.run.axis = k;
                        queue.push_back(k);
                    }
                }
            }
        }
        uint8_t in_flight_n = 0, downloading = 0;
        for (auto &a : axes) {
            if (a.relayed && in_flight(a.run)) {
                in_flight_n++;
                if (a.run.phase == AxisPhase::Downloading) downloading++;
            }
        }
        // OtaApSession::serve_queue
        for (size_t i = 0; i < queue.size();) {
            SimAxis &a = axes[queue[i] - 1];
            bool turn = batch.may_start(in_flight_n, now);
            if (!turn && !a.run.waiting) {
                i++;
                continue;
            }
            RelayGate gate = relay_gate(a.run, a.online(now), now);
            if (gate == RelayGate::GiveUp) {
                queue.erase(queue.begin() + i);
                fail(a.run, "offline", now);
                a.t_finished = now;
                res.failed++;
                continue;
            }
            if (gate == RelayGate::Wait || !turn) {
                i++;
                continue;
            }
            queue.erase(queue.begin() + i);
            a.http.reset();
            a.info = AxisObservation();
            a.relayed = true;
            a.t_relay = now;
            on_request_sent(a.run, now);
            batch.on_relayed(now);
            if (any_relay && now - last_relay < res.min_relay_gap_ms) res.min_relay_gap_ms = now - last_relay;
            any_relay = true;
            last_relay = now;
            res.relay_order.push_back(a.run.axis);
            in_flight_n++;
        }
        if (in_flight_n > res.max_in_flight) res.max_in_flight = in_flight_n;
        if (downloading > res.max_downloading) res.max_downloading = downloading;
        bool all_done = queue.empty();
        for (auto &a : axes) all_done = all_done && is_finished(a.run.phase);
        if (all_done) {
            res.total_ms = now;
            break;
        }
    }
    return res;
}
}  // namespace

// The plan's §8 per-axis model (~30 s from relay to DeviceInfo): 4 axes with
// batch 1 / 2 / 4. Batch 4 meets the phase-4 exit criterion (<= 60 s) with the
// stagger; the stagger keeps reboots >= 5 s apart in every case.
void test_parallel_schedule_timing(void) {
    const uint8_t batches[3] = {1, 2, 4};
    uint32_t totals[3];
    for (int b = 0; b < 3; b++) {
        std::vector<SimAxis> axes(4);
        SimResult r = simulate(axes, batches[b]);
        TEST_ASSERT_EQUAL_UINT8(4, r.confirmed);
        TEST_ASSERT_EQUAL_UINT8(0, r.failed);
        TEST_ASSERT_EQUAL_UINT8(batches[b], r.max_in_flight);
        TEST_ASSERT_TRUE(r.min_relay_gap_ms >= k_stagger_ms);
        TEST_ASSERT_TRUE(r.min_done_gap_ms >= k_stagger_ms - 100);  // reboots staggered too (equal axes)
        TEST_ASSERT_EQUAL_UINT8(1, r.relay_order[0]);
        TEST_ASSERT_EQUAL_UINT8(4, r.relay_order[3]);  // request order
        totals[b] = r.total_ms;
        printf("  batch %u: 4 axes in %.1f s, max %u downloading\n", (unsigned)batches[b], totals[b] / 1000.0, (unsigned)r.max_downloading);
    }
    TEST_ASSERT_TRUE(totals[0] > 110000 && totals[0] < 130000);  // 4 x ~30 s
    TEST_ASSERT_TRUE(totals[1] < 75000);
    TEST_ASSERT_TRUE(totals[2] <= 60000);  // phase-4 exit criterion
    TEST_ASSERT_TRUE(totals[2] < totals[1] && totals[1] < totals[0]);
}

// One axis of a batch fails (never joins): only its slot is freed, after its
// own 30 s join timeout; the others carry on, and a retry (the plugin's new
// request) is served while the others are still in flight.
void test_parallel_failure_and_retry(void) {
    std::vector<SimAxis> axes(4);
    axes[1].never_joins = true;
    SimResult r = simulate(axes, 2);
    TEST_ASSERT_EQUAL_UINT8(3, r.confirmed);
    TEST_ASSERT_EQUAL_UINT8(1, r.failed);
    TEST_ASSERT_EQUAL_STRING("no_join", axes[1].run.fail_reason);
    TEST_ASSERT_TRUE(r.max_in_flight <= 2);
    TEST_ASSERT_TRUE(r.min_relay_gap_ms >= k_stagger_ms);
    // Axis 2 failed at 5 s + 30 s; axis 3 had taken axis 1's slot at ~30 s,
    // so axis 4 starts when axis 2's slot frees at ~35 s.
    TEST_ASSERT_TRUE(axes[1].t_finished >= 35000 && axes[1].t_finished < 35200);
    TEST_ASSERT_TRUE(axes[3].t_relay >= axes[1].t_finished && axes[3].t_relay < axes[1].t_finished + 200);

    std::vector<SimAxis> again(4);
    again[1].never_joins = true;
    SimResult rr = simulate(again, 2, /*retry_once*/ true);
    TEST_ASSERT_EQUAL_UINT8(4, rr.confirmed);  // the retry of axis 2 got through
    TEST_ASSERT_EQUAL_UINT8(1, rr.failed);     // its first attempt
    TEST_ASSERT_EQUAL_UINT8(5, (uint8_t)rr.relay_order.size());
    TEST_ASSERT_TRUE(rr.max_in_flight <= 2);
    TEST_ASSERT_TRUE(rr.min_relay_gap_ms >= k_stagger_ms);
}

// Fix requested by the user, in the schedule: an axis offline when its turn
// comes waits without a slot (the others go ahead) and is updated once back;
// one that never comes back fails "offline" after the bound, others unaffected.
void test_parallel_offline_axis_waits(void) {
    // Batch 2, axis 1 off CAN for the first 3 s: axis 2 takes the first
    // slot, axis 1 the second one at the stagger (5 s), before axis 3.
    std::vector<SimAxis> axes(4);
    axes[0].offline_from = 0;
    axes[0].offline_to = 3000;
    SimResult r = simulate(axes, 2);
    TEST_ASSERT_EQUAL_UINT8(4, r.confirmed);
    TEST_ASSERT_EQUAL_UINT8(0, r.failed);
    TEST_ASSERT_EQUAL_UINT8(2, r.relay_order[0]);
    TEST_ASSERT_EQUAL_UINT8(1, r.relay_order[1]);
    TEST_ASSERT_TRUE(axes[0].t_relay >= k_stagger_ms && axes[0].t_relay < k_stagger_ms + 200);
    TEST_ASSERT_TRUE(r.min_relay_gap_ms >= k_stagger_ms);

    // Batch 4, axis 1 back after 10 s: it keeps its place in the queue and
    // takes the 10 s stagger slot, ahead of axis 4.
    std::vector<SimAxis> late(4);
    late[0].offline_from = 0;
    late[0].offline_to = 10000;
    SimResult l = simulate(late, 4);
    TEST_ASSERT_EQUAL_UINT8(4, l.confirmed);
    TEST_ASSERT_EQUAL_UINT8(1, l.relay_order[2]);
    TEST_ASSERT_EQUAL_UINT8(4, l.relay_order[3]);
    TEST_ASSERT_TRUE(late[0].t_relay >= 2 * k_stagger_ms && late[0].t_relay < 2 * k_stagger_ms + 200);

    std::vector<SimAxis> gone(4);
    gone[2].offline_from = 0;
    gone[2].offline_to = 0xFFFFFFFFu;  // axis 3 never comes back
    SimResult g = simulate(gone, 2);
    TEST_ASSERT_EQUAL_UINT8(3, g.confirmed);
    TEST_ASSERT_EQUAL_UINT8(1, g.failed);
    TEST_ASSERT_EQUAL_STRING("offline", gone[2].run.fail_reason);
    TEST_ASSERT_FALSE(gone[2].relayed);
    TEST_ASSERT_TRUE(gone[2].t_finished - gone[2].run.t_wait_start_ms >= k_online_wait_ms);
    TEST_ASSERT_TRUE(gone[2].t_finished - gone[2].run.t_wait_start_ms < k_online_wait_ms + 200);

    // A 2 s gap mid-run, before its turn, changes nothing.
    std::vector<SimAxis> blip(4);
    blip[3].offline_from = 20000;
    blip[3].offline_to = 22000;
    SimResult b = simulate(blip, 2);
    TEST_ASSERT_EQUAL_UINT8(4, b.confirmed);
    TEST_ASSERT_EQUAL_UINT8(0, b.failed);
}

// Phase 1 hazard: a retry relayed while the previous attempt's transfer still
// holds its worker. Only the most recent transfer counts.
void test_counters_overlapping_transfers(void) {
    AxisCounters c;
    uint32_t json, bins, aborts, bytes;
    bool complete;
    c.reset();
    uint32_t old_gen = c.begin_transfer();
    c.progress(old_gen, 50000);
    observe_counters(c, json, bins, aborts, complete, bytes);
    TEST_ASSERT_EQUAL_UINT32(1, bins);
    TEST_ASSERT_EQUAL_UINT32(50000, bytes);

    // Retry: the session resets the counters at relay, the axis joins again
    // and starts a new download, while the old worker is still stalled.
    c.reset();
    c.json_served();
    uint32_t new_gen = c.begin_transfer();
    TEST_ASSERT_TRUE(new_gen != old_gen);
    c.progress(new_gen, 1436);
    c.progress(old_gen, 60000);                          // stale slice: ignored
    TEST_ASSERT_FALSE(c.end_transfer(old_gen, false));   // stale abort: ignored
    observe_counters(c, json, bins, aborts, complete, bytes);
    TEST_ASSERT_EQUAL_UINT32(1, json);
    TEST_ASSERT_EQUAL_UINT32(1, bins);
    TEST_ASSERT_EQUAL_UINT32(0, aborts);
    TEST_ASSERT_FALSE(complete);
    TEST_ASSERT_EQUAL_UINT32(1436, bytes);

    // The state machine therefore does not fail the new attempt.
    AxisRun run;
    run.axis = 1;
    on_request_sent(run, 0);
    AxisObservation obs;
    observe_counters(c, obs.json_hits, obs.bin_requests, obs.bin_aborts, obs.bin_complete, obs.bytes_sent);
    run_steps(run, obs, 100);
    TEST_ASSERT_EQUAL(AxisPhase::Downloading, run.phase);

    // A stale *complete* doesn't complete the new one either.
    TEST_ASSERT_FALSE(c.end_transfer(old_gen, true));
    observe_counters(c, json, bins, aborts, complete, bytes);
    TEST_ASSERT_FALSE(complete);
    TEST_ASSERT_TRUE(c.end_transfer(new_gen, true));
    observe_counters(c, json, bins, aborts, complete, bytes);
    TEST_ASSERT_TRUE(complete);
    TEST_ASSERT_EQUAL_UINT32(0, aborts);

    // The axis restarts its download within one attempt: the first transfer's
    // late abort is ignored, the second one's counts.
    c.reset();
    uint32_t a = c.begin_transfer();
    uint32_t b = c.begin_transfer();
    TEST_ASSERT_FALSE(c.end_transfer(a, false));
    observe_counters(c, json, bins, aborts, complete, bytes);
    TEST_ASSERT_EQUAL_UINT32(2, bins);
    TEST_ASSERT_EQUAL_UINT32(0, aborts);
    TEST_ASSERT_TRUE(c.end_transfer(b, false));
    observe_counters(c, json, bins, aborts, complete, bytes);
    TEST_ASSERT_EQUAL_UINT32(1, aborts);

    // A reset (new relay) clears a finished transfer's result.
    c.reset();
    observe_counters(c, json, bins, aborts, complete, bytes);
    TEST_ASSERT_EQUAL_UINT32(0, aborts);
    TEST_ASSERT_FALSE(complete);
    TEST_ASSERT_EQUAL_UINT32(0, bins);
}

// N axes downloading at once share the progress budget: <= 4 records/s
// overall, and every axis still gets a record about every N x 250 ms.
void test_status_budget_parallel(void) {
    for (uint8_t n = 1; n <= k_max_parallel; n++) {
        StatusRate rates[k_max_axes];
        StatusBudget budget;
        uint32_t per_axis[k_max_axes] = {};
        uint32_t max_gap[k_max_axes] = {};
        uint32_t total = 0;
        uint32_t bytes = 0;
        const uint32_t duration = 20000;
        for (uint32_t now = 0; now < duration; now += 20) {  // a poll every ~20 ms
            bytes += 1436;  // every axis' bytes move
            bool due[k_max_axes] = {};
            for (uint8_t i = 0; i < n; i++) due[i] = status_due(rates[i], false, true, bytes, now);
            if (!budget_allows(budget, now)) continue;
            int i = pick_oldest_due(rates, due, k_max_axes, now);
            if (i < 0) continue;
            if (rates[i].sent && now - rates[i].t_last_ms > max_gap[i]) max_gap[i] = now - rates[i].t_last_ms;
            status_sent(rates[i], bytes, now);
            budget_used(budget, now);
            per_axis[i]++;
            total++;
        }
        uint32_t seconds = duration / 1000;
        TEST_ASSERT_TRUE(total <= seconds * (1000 / k_status_shared_gap_ms) + 1);
        for (uint8_t i = 0; i < n; i++) {
            TEST_ASSERT_TRUE(per_axis[i] >= seconds * 3 / 4);  // every bar keeps moving
            TEST_ASSERT_TRUE(max_gap[i] <= 1100);              // batch 4: about once a second
        }
        if (n == 1) TEST_ASSERT_TRUE(total <= seconds * 2 + 1);  // sequential: unchanged 2 Hz
    }
}

// ---- OtaAp: declined vs. client failure, retry policy (phase 4, user report) -----

void test_version_cmp(void) {
    TEST_ASSERT_EQUAL_INT(0, version_cmp("0.4.9", "0.4.9"));
    TEST_ASSERT_TRUE(version_cmp("0.4.8", "0.4.9") < 0);
    TEST_ASSERT_TRUE(version_cmp("0.4.10", "0.4.9") > 0);  // numeric, not lexical
    TEST_ASSERT_TRUE(version_cmp("1.0", "0.9.9") > 0);
    TEST_ASSERT_EQUAL_INT(0, version_cmp("0.4", "0.4.0"));
}

void test_classify_decline(void) {
    const char *b = "CK-AT_A6_V1.0";
    // Explained -> declined (final).
    TEST_ASSERT_EQUAL_STRING(k_fail_declined, classify_decline("0.4.9", b, "0.4.9", b, false, false));  // equal
    TEST_ASSERT_EQUAL_STRING(k_fail_declined, classify_decline("0.4.9", b, "0.4.9", b, false, true));   // equal even with downgrades
    TEST_ASSERT_EQUAL_STRING(k_fail_declined, classify_decline("0.5.0", b, "0.4.9", b, false, false));  // newer, no downgrade
    TEST_ASSERT_EQUAL_STRING(k_fail_declined, classify_decline("0.4.5", "OTHER", "0.4.9", b, true, true));  // other board
    // Unexplained -> client_failed (retryable): the user's case.
    TEST_ASSERT_EQUAL_STRING(k_fail_client, classify_decline("0.4.5", b, "0.4.9", b, false, false));   // older: should update
    TEST_ASSERT_EQUAL_STRING(k_fail_client, classify_decline("0.5.0", b, "0.4.9", b, false, true));    // newer, downgrade allowed
    TEST_ASSERT_EQUAL_STRING(k_fail_client, classify_decline("0.4.9", b, "0.4.9", b, true, false));    // force serves Version ""
    TEST_ASSERT_EQUAL_STRING(k_fail_client, classify_decline("", "", "0.4.9", b, false, false));       // unknown: prefer retry
    TEST_ASSERT_EQUAL_STRING(k_fail_client, classify_decline("0.4.5", "", "0.4.9", b, false, false));  // board unknown
    TEST_ASSERT_TRUE(strlen(k_fail_client) <= 20);
}

// The declined window restarts with every JSON fetch (a >= 0.4.9 axis retries).
void test_declined_window_restarts(void) {
    AxisRun run;
    run.axis = 1;
    AxisObservation obs;
    on_request_sent(run, 0);
    obs.json_hits = 1;
    run_steps(run, obs, 1000);
    TEST_ASSERT_EQUAL(AxisPhase::Joined, run.phase);
    obs.json_hits = 2;
    run_steps(run, obs, 1000 + k_declined_timeout_ms - 100);  // retry fetched the JSON again
    run_steps(run, obs, 1000 + k_declined_timeout_ms + 100);
    TEST_ASSERT_EQUAL(AxisPhase::Joined, run.phase);
    run_steps(run, obs, 1000 + 2 * k_declined_timeout_ms - 100);
    TEST_ASSERT_EQUAL(AxisPhase::Failed, run.phase);
    TEST_ASSERT_EQUAL_STRING("declined", run.fail_reason);  // the session then classifies it
}

void test_retry_policy(void) {
    // Retried twice, then the final round, then final.
    TEST_ASSERT_EQUAL(RetryDecision::Retry, retry_decision("client_failed", 1, 0, false));
    TEST_ASSERT_EQUAL(RetryDecision::Retry, retry_decision("no_join", 2, 0, false));
    TEST_ASSERT_EQUAL(RetryDecision::FinalRound, retry_decision("no_join", 3, 0, false));
    TEST_ASSERT_EQUAL(RetryDecision::Final, retry_decision("no_join", 4, 0, true));
    TEST_ASSERT_EQUAL(RetryDecision::Retry, retry_decision("something_new", 1, 0, false));  // unknown codes retry
    // Final at once.
    TEST_ASSERT_EQUAL(RetryDecision::Final, retry_decision("declined", 1, 0, false));
    TEST_ASSERT_EQUAL(RetryDecision::Final, retry_decision("aborted", 1, 0, false));
    // Rollback: once retried, twice final.
    TEST_ASSERT_EQUAL(RetryDecision::Retry, retry_decision("rolled_back", 1, 1, false));
    TEST_ASSERT_EQUAL(RetryDecision::Final, retry_decision("rolled_back", 2, 2, false));
    TEST_ASSERT_EQUAL_UINT8(2, k_retry_count);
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

    // Phase 4: batch size. Its digit is not an axis.
    r = parse_console("ota-ap all batch 2");
    TEST_ASSERT_EQUAL(ConsoleCmd::Start, r.cmd);
    TEST_ASSERT_TRUE(r.all);
    TEST_ASSERT_EQUAL_UINT8(2, r.batch);
    TEST_ASSERT_EQUAL_UINT8(0, r.axis_mask);
    r = parse_console("ota-ap batch 4 1,2,3,4 force");
    TEST_ASSERT_EQUAL(ConsoleCmd::Start, r.cmd);
    TEST_ASSERT_EQUAL_UINT8(4, r.batch);
    TEST_ASSERT_EQUAL_UINT8(0x0F, r.axis_mask);
    TEST_ASSERT_TRUE(r.force);
    TEST_ASSERT_EQUAL_UINT8(0, parse_console("ota-ap 1").batch);
    TEST_ASSERT_EQUAL(ConsoleCmd::Help, parse_console("ota-ap all batch").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::Help, parse_console("ota-ap all batch 5").cmd);  // > k_max_parallel
    TEST_ASSERT_EQUAL(ConsoleCmd::Help, parse_console("ota-ap all batch 0").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::Help, parse_console("ota-ap batch 2").cmd);      // no axes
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
    RUN_TEST(test_clamp_parallel_and_stations);
    RUN_TEST(test_batch_slots_and_stagger);
    RUN_TEST(test_relay_gate_online_wait);
    RUN_TEST(test_parallel_schedule_timing);
    RUN_TEST(test_parallel_failure_and_retry);
    RUN_TEST(test_parallel_offline_axis_waits);
    RUN_TEST(test_counters_overlapping_transfers);
    RUN_TEST(test_status_budget_parallel);
    RUN_TEST(test_version_cmp);
    RUN_TEST(test_classify_decline);
    RUN_TEST(test_declined_window_restarts);
    RUN_TEST(test_retry_policy);
    RUN_TEST(test_console);
    return UNITY_END();
}
