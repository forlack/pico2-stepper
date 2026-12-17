#pragma once
// Motion Protocol v1: unified JSON control/telemetry + C1 Binary Cartesian streaming.
//
// Control, calibration, config and telemetry are newline-delimited commands -> JSON lines out
// (see Controller::handle in controller.cpp and protocol.cpp).
//
// High-throughput motion streaming uses C1 Binary Cartesian frames on the same byte stream
// (WebSocket binary frames or USB serial):
//   Header (8 bytes, little-endian):
//     [0] = 0x02 (STX), [1] = 'M' (0x4D), [2] = kind (2 = C1 Cartesian), [3] = flags (bit 0: end)
//     [4..5] = uint16_t seq, [6..7] = uint16_t payload_len (multiple of 16, <= 1536)
//   Payload: payload_len / 16 packed BinCartesianOp records (16 bytes each)
//   Trailer: uint32_t crc32 (IEEE CRC32 over header[2..7] + payload)
//
// Each completed batch replies with one JSON credit ACK:
//   {"type":"ack","seq":N,"room":R,"ops":O}  or  {"type":"ack","seq":N,"error":"..."}
#include <cstddef>
#include <cstdint>

namespace proto {
constexpr const char* kVersion = "motion/1";
constexpr uint8_t kMagic0 = 0x02;
constexpr uint8_t kMagic1 = 'M';
constexpr uint8_t kKindCartesian = 2;
constexpr uint8_t kFlagEnd = 0x01;
constexpr uint8_t kCancelByte = 0x18;  // Ctrl-X: instant soft-stop + lift pen + flush batches

inline uint32_t crc32_update(uint32_t crc, const uint8_t* data, size_t len) {
    crc = ~crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}
}  // namespace proto
