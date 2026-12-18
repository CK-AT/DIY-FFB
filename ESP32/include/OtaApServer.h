#pragma once
#include <Arduino.h>
#include <LogOutput.h>
#include <stdint.h>

#include "OtaApLogic.h"

// The gateway's minimal OTA HTTP server on lwIP sockets (Plan 31 §3.2, §3.4).
// Serves the gateway's own running app image to the axes:
//   GET /a/<k>/update_info.json   GET /a/<k>/firmware.bin
// Request parsing and response text: OtaHttp.h (natively tested).
//
// Tasks (all on core 1; the gateway runs no physics task, the WiFi/lwIP tasks
// and CommManagerTask sit on core 0):
//  - listener "OtaHttpL": prepares the image (once per uptime, see below), then
//    select()s on :80 with a 250 ms tick so it notices stop requests, and
//    hands each connection to
//  - one worker "OtaHttpW" per connection, at most max_workers at a time; more
//    connections are answered 503 and closed. Every socket call has a timeout,
//    so one slow or dead client ties up only its own worker, never the server.
//
// The image: esp_image_verify() of the running partition gives its length
// (segments + padding + checksum + appended SHA-256) and proves it intact, so
// a corrupt slot is never served. The range is mmap'ed once and kept mapped
// for the uptime (20 x 64 KB MMU pages); bodies are sent straight from the
// mapping. Reads through the cache never disable it, unlike
// esp_partition_read(), so USB and the (not IRAM-safe) CAN RX ISR keep running.
// The MD5 is computed once over the mapping and cached.
namespace OtaApServer {

// Session/server log line: to the host (LogOutput, USB) and to UART0 (CH343),
// where the phase-1 debug trigger is typed and read on the bench.
template <typename... Params>
void log_line(const char *fmt, Params... params) {
    char line[MAX_LOG_LINE_LENGTH];
    snprintf(line, sizeof(line), fmt, params...);
    Serial.printf("%s\n", line);
    LogOutput::printf("%s", line);
}

enum class ImageState : uint8_t { None, Preparing, Ready, Failed };

struct ImageInfo {
        const uint8_t *data = nullptr;  // mmap'ed image
        uint32_t len = 0;               // bytes served = firmware.bin size
        char md5[33] = {};
        char label[17] = {};            // running partition, "app0"/"app1"
        uint32_t prep_ms = 0;           // verify + MD5 time of the first prepare
};

// Starts the listener task (core 1). version/board must stay valid while the
// server runs (string literals). Returns false if a previous server is still
// shutting down or the task cannot be created.
bool start(const char *version, const char *board, uint8_t max_workers);
// Asks the listener and all workers to finish; they notice within ~1 s.
void request_stop(void);
// Listener or any worker still alive.
bool is_running(void);
// Listener bound and listening.
bool is_listening(void);
// Listener gave up (bind/listen failed, image failed).
bool has_failed(void);
const char *error(void);

ImageState image_state(void);
const ImageInfo &image(void);

// Host part of the URLs in update_info.json ("192.168.4.1"). Set once the AP
// is up, before any axis is told to fetch.
void set_host(const char *host);

// Only axes the session has asked to update are served (others: 403). force:
// serve Version "" (unconditional install), see OtaHttp::build_info_json.
void allow_axis(uint8_t axis, bool force);
void disallow_all(void);
// Clears the per-axis counters (call before relaying the request).
void reset_axis(uint8_t axis);
// Fills the HTTP part of the observation (json_hits, bin_*, bytes_sent).
void observe(uint8_t axis, OtaAp::AxisObservation &obs);
// millis() of the last request of any kind (0 = none yet).
uint32_t last_request_ms(void);

}  // namespace OtaApServer
