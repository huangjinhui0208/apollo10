#pragma once

#include <atomic>
#include <cstdint>
#include <unistd.h>

namespace apollo {
namespace common {
namespace util {

constexpr uint8_t kTraceKindLidar        = 0x01;
constexpr uint8_t kTraceKindCamera       = 0x02;
constexpr uint8_t kTraceKindRadar        = 0x03;
constexpr uint8_t kTraceKindFusion       = 0xF0;
constexpr uint8_t kTraceKindTrafficLight = 0xFE;
constexpr uint8_t kTraceKindLane         = 0xFF;

// Layout: [8b kind][8b idx][16b pid16][32b local_seq]
inline uint64_t MakeTraceId(uint8_t kind, uint8_t idx, uint32_t local_seq) {
  static const uint16_t pid16 = static_cast<uint16_t>(getpid() & 0xFFFF);
  return (static_cast<uint64_t>(kind)  << 56) |
         (static_cast<uint64_t>(idx)   << 48) |
         (static_cast<uint64_t>(pid16) << 32) |
         static_cast<uint64_t>(local_seq);
}

inline uint8_t  TraceKind(uint64_t trace_id) { return (trace_id >> 56) & 0xFFu; }
inline uint8_t  TraceIdx (uint64_t trace_id) { return (trace_id >> 48) & 0xFFu; }
inline uint32_t TraceSeq (uint64_t trace_id) { return static_cast<uint32_t>(trace_id & 0xFFFFFFFFu); }

}  // namespace util
}  // namespace common
}  // namespace apollo
