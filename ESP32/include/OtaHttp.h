#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// The gateway's OTA HTTP server (Plan 31 §3.4): request parsing, routing and
// response generation. Pure logic, no sockets, so the native tests cover it;
// the socket side is OtaApServer.cpp.
//
// The client is the unchanged 0.4.x axis firmware's ESP32OTAPull (Arduino
// HTTPClient, include/ESP32OTAPull.h). What that client needs, and therefore
// what this server always does:
//  - HTTP/1.0 responses with an explicit Content-Length. The download loop is
//    `while (connected && offset < http.getSize())`; a chunked or length-less
//    response gives getSize() == -1, the loop never runs and the axis reports
//    WRITE_ERROR. So never chunked, never without a length.
//  - Connection: close, one request per connection. HTTPClient is set to
//    useHTTP10(true) and does not reuse the connection anyway.
//  - update_info.json is fetched twice per update (OTA_CHECK, then OTA_UPDATE),
//    and only these keys are read: Configurations[] -> Board, Device, Version,
//    Config, MD5, URL. Device/Config are omitted here (= match any).
namespace OtaHttp {

constexpr uint8_t k_max_axis = 8;          // AxisID 1..8
constexpr size_t k_max_request_len = 1024; // request line + headers we accept
constexpr size_t k_json_max_len = 320;
constexpr size_t k_header_max_len = 192;

enum class Route : uint8_t {
    InfoJson,          // GET /a/<k>/update_info.json
    Firmware,          // GET /a/<k>/firmware.bin
    NotFound,          // well-formed, unknown path (or axis out of range)
    BadRequest,        // not a parseable HTTP request line
    MethodNotAllowed,  // anything but GET/HEAD
};

struct Request {
        Route route = Route::BadRequest;
        uint8_t axis = 0;   // 1..8 for InfoJson/Firmware, else 0
        bool head = false;  // HEAD: headers only (handy for `curl -I`)
};

// Offset just past the blank line ending the header block, or -1 if it has
// not arrived yet. Accepts "\r\n\r\n" and bare "\n\n".
inline int find_header_end(const char *buf, size_t len) {
    for (size_t i = 0; i + 1 < len; i++) {
        if (buf[i] == '\n' && buf[i + 1] == '\n') return (int)(i + 2);
        if (i + 3 < len && buf[i] == '\r' && buf[i + 1] == '\n' && buf[i + 2] == '\r' && buf[i + 3] == '\n') return (int)(i + 4);
    }
    return -1;
}

// Parses "<METHOD> <path> HTTP/1.x" from the start of buf (the request line
// ends at the first '\r' or '\n'). Query strings are ignored.
inline Request parse_request_line(const char *buf, size_t len) {
    Request req;
    size_t line_len = 0;
    while (line_len < len && buf[line_len] != '\r' && buf[line_len] != '\n') line_len++;
    size_t sp1 = 0;
    while (sp1 < line_len && buf[sp1] != ' ') sp1++;
    if (sp1 == 0 || sp1 >= line_len) return req;  // BadRequest
    size_t path_start = sp1 + 1;
    size_t sp2 = path_start;
    while (sp2 < line_len && buf[sp2] != ' ') sp2++;
    if (sp2 == path_start || sp2 >= line_len) return req;  // no path or no version
    if (line_len - (sp2 + 1) < 8 || strncmp(buf + sp2 + 1, "HTTP/1.", 7) != 0) return req;

    bool is_get = (sp1 == 3 && strncmp(buf, "GET", 3) == 0);
    bool is_head = (sp1 == 4 && strncmp(buf, "HEAD", 4) == 0);
    if (!is_get && !is_head) {
        req.route = Route::MethodNotAllowed;
        return req;
    }
    req.head = is_head;
    req.route = Route::NotFound;

    size_t path_len = sp2 - path_start;
    for (size_t i = 0; i < path_len; i++) {
        if (buf[path_start + i] == '?') {
            path_len = i;
            break;
        }
    }
    const char *path = buf + path_start;
    // "/a/<k>/<file>", k a single digit 1..8
    if (path_len < 5 || strncmp(path, "/a/", 3) != 0) return req;
    char k = path[3];
    if (k < '1' || k > ('0' + k_max_axis) || path[4] != '/') return req;
    const char *file = path + 5;
    size_t file_len = path_len - 5;
    static const char k_info[] = "update_info.json";
    static const char k_bin[] = "firmware.bin";
    if (file_len == sizeof(k_info) - 1 && strncmp(file, k_info, file_len) == 0) {
        req.route = Route::InfoJson;
    } else if (file_len == sizeof(k_bin) - 1 && strncmp(file, k_bin, file_len) == 0) {
        req.route = Route::Firmware;
    } else {
        return req;
    }
    req.axis = (uint8_t)(k - '0');
    return req;
}

// Copies src into dst as JSON string content (quotes/backslashes/control
// characters escaped). Returns false if it does not fit.
inline bool json_escape(char *dst, size_t dst_len, const char *src) {
    size_t o = 0;
    for (const char *p = src ? src : ""; *p; p++) {
        unsigned char c = (unsigned char)*p;
        char esc[7] = {};
        size_t n;
        if (c == '"' || c == '\\') {
            esc[0] = '\\';
            esc[1] = (char)c;
            n = 2;
        } else if (c < 0x20) {
            snprintf(esc, sizeof(esc), "\\u%04x", c);
            n = 6;
        } else {
            esc[0] = (char)c;
            n = 1;
        }
        if (o + n >= dst_len) return false;
        memcpy(dst + o, esc, n);
        o += n;
    }
    if (o >= dst_len) return false;
    dst[o] = '\0';
    return true;
}

// The update_info.json for axis k, in the format ESP32OTAPull parses:
//   {"Configurations":[{"Board":"...","Version":"...","MD5":"...","URL":"http://<host>/a/<k>/firmware.bin"}]}
// force: Version "" -> the client installs unconditionally. Needed for a
// same-version reinstall, because the client never reinstalls an equal
// version, not even with allow_downgrades (versionCmp != 0, Plan 31 §4).
// Returns the length written, 0 if it does not fit.
inline size_t build_info_json(char *out, size_t out_len, const char *board, const char *version, const char *md5, const char *host,
                              uint8_t axis, bool force) {
    char e_board[64], e_version[48], e_md5[40], e_host[48];
    if (!json_escape(e_board, sizeof(e_board), board)) return 0;
    if (!json_escape(e_version, sizeof(e_version), force ? "" : version)) return 0;
    if (!json_escape(e_md5, sizeof(e_md5), md5)) return 0;
    if (!json_escape(e_host, sizeof(e_host), host)) return 0;
    int n = snprintf(out, out_len,
                     "{\"Configurations\":[{\"Board\":\"%s\",\"Version\":\"%s\",\"MD5\":\"%s\","
                     "\"URL\":\"http://%s/a/%u/firmware.bin\"}]}",
                     e_board, e_version, e_md5, e_host, (unsigned)axis);
    if (n <= 0 || (size_t)n >= out_len) return 0;
    return (size_t)n;
}

// The info URL relayed to axis k (StartOtaUpdate.info_json_url, max 150).
inline size_t build_info_url(char *out, size_t out_len, const char *host, uint8_t axis) {
    int n = snprintf(out, out_len, "http://%s/a/%u/update_info.json", host, (unsigned)axis);
    if (n <= 0 || (size_t)n >= out_len) return 0;
    return (size_t)n;
}

inline const char *status_text(int status) {
    switch (status) {
        case 200: return "OK";
        case 400: return "Bad Request";
        case 403: return "Forbidden";
        case 404: return "Not Found";
        case 405: return "Method Not Allowed";
        case 503: return "Service Unavailable";
        default: return "Error";
    }
}

// Always HTTP/1.0, always Content-Length, always Connection: close (see the
// namespace comment for why). Returns the length written, 0 if it does not fit.
inline size_t build_response_header(char *out, size_t out_len, int status, const char *content_type, uint32_t content_length) {
    int n = snprintf(out, out_len,
                     "HTTP/1.0 %d %s\r\n"
                     "Content-Type: %s\r\n"
                     "Content-Length: %lu\r\n"
                     "Connection: close\r\n"
                     "\r\n",
                     status, status_text(status), content_type, (unsigned long)content_length);
    if (n <= 0 || (size_t)n >= out_len) return 0;
    return (size_t)n;
}

}  // namespace OtaHttp
