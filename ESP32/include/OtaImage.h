#pragma once
#include <stddef.h>
#include <stdint.h>

// Length of an ESP32 app image as it sits in flash, computed from its headers
// (Plan 31 §3.2). Pure logic, no IDF calls, so the native tests can run it on
// the real OTA/firmware_*.bin.
//
// Why it matters: the gateway serves its own running app partition to the axes,
// and the axes' ESP32OTAPull checks the MD5 from update_info.json over exactly
// the bytes it receives (Update.setMD5 + Update.end). The slot is 3.19 MB; the
// image is ~1.26 MB. Serving the image length, no more and no less, makes the
// served bytes identical to firmware.bin, so the MD5 equals the .bin's.
//
// Layout (esptool elf2image / IDF esp_image_format.c process_checksum):
//   24 B image header (magic 0xE9, segment_count @1, hash_appended @23)
//   per segment: 8 B header (load_addr, data_len) + data_len bytes
//   zero padding so that the 1-byte checksum ends on a 16-byte boundary
//   + 32 B SHA-256 when hash_appended == 1 (IDF counts it in image_len)
namespace OtaImage {

constexpr uint8_t k_magic = 0xE9;
constexpr size_t k_header_len = 24;
constexpr size_t k_segment_header_len = 8;
constexpr size_t k_hash_len = 32;
constexpr uint8_t k_max_segments = 16;  // ESP_IMAGE_MAX_SEGMENTS

// read(offset, dst, len) -> true on success. Lets the device read from the
// mmap'ed partition and the native test from a file or a buffer.
template <typename ReadFn>
bool compute_length_with(ReadFn read, uint32_t max_len, uint32_t &out_len) {
    uint8_t header[k_header_len];
    if (!read(0, header, sizeof(header))) return false;
    if (header[0] != k_magic) return false;
    uint8_t segment_count = header[1];
    if (segment_count == 0 || segment_count > k_max_segments) return false;
    uint8_t hash_appended = header[23];
    uint64_t pos = k_header_len;
    for (uint8_t i = 0; i < segment_count; i++) {
        uint8_t seg[k_segment_header_len];
        if (pos + k_segment_header_len > max_len) return false;
        if (!read((uint32_t)pos, seg, sizeof(seg))) return false;
        uint32_t data_len = (uint32_t)seg[4] | ((uint32_t)seg[5] << 8) | ((uint32_t)seg[6] << 16) | ((uint32_t)seg[7] << 24);
        pos += k_segment_header_len + (uint64_t)data_len;
        if (pos > max_len) return false;
    }
    // One checksum byte, padded so the image ends on a 16-byte boundary.
    pos = (pos + 1 + 15) & ~(uint64_t)15;
    if (hash_appended == 1) pos += k_hash_len;
    if (pos > max_len) return false;
    out_len = (uint32_t)pos;
    return true;
}

// Convenience for an image already in memory (or mmap'ed).
inline bool compute_length(const uint8_t *data, uint32_t data_len, uint32_t &out_len) {
    return compute_length_with(
        [data, data_len](uint32_t off, uint8_t *dst, size_t len) {
            if ((uint64_t)off + len > data_len) return false;
            for (size_t i = 0; i < len; i++) dst[i] = data[off + i];
            return true;
        },
        data_len, out_len);
}

}  // namespace OtaImage
