
// drone_link.h --- binary UART protocol for HW11 (lesson 4.4)
// Shared by the physics simulator, the checker, and the student's program.
//
// Frame on the wire:
//   [0]           MAGIC0 = 0xA5
//   [1]           MAGIC1 = 0x5A
//   [2]           TYPE (1 byte)   --- packet type (PacketType)
//   [3]           LEN  (1 byte)   --- payload length in bytes
//   [4..4+LEN-1]  payload         --- payload data (little-endian)
//   [..]          CRC16 (2 bytes, LE) --- CRC-16/CCITT-FALSE over TYPE+LEN+payload
//
// All multi-byte fields are little-endian (as on ARM/x86 by default).
// The frame is self-synchronizing: the receiver searches for MAGIC0,MAGIC1, then reads LEN and CRC.

#ifndef DRONE_LINK_H
#define DRONE_LINK_H

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace dlink {

constexpr uint8_t MAGIC0 = 0xA5;
constexpr uint8_t MAGIC1 = 0x5A;

enum PacketType : uint8_t
{
   PKT_TELEMETRY = 0x01, // drone state at the current moment
   PKT_TARGET    = 0x02, // position of a single target (sent periodically for each target)
   PKT_AMMO      = 0x03, // ammunition parameters + hitRadius (sent once at startup)
   PKT_RESULT    = 0x04, // checker verdict (HIT/MISS) — only on a real Raspberry Pi,
                         // sent back over UART
   PKT_CONTROL   = 0x05, // CONTROL: student -> checker (acceleration and turn rate)
   PKT_CONFIG    = 0x06, // Mission parameters from config (checker -> student, once
                         // at start, like AMMO)
};

#pragma pack(push, 1)

// PKT_TELEMETRY ---  what the student reads and parses
struct Telemetry
{
   uint32_t t_ms;   // time since start, milliseconds (timestamp)
   float x, y;      // drone position in the plane, m
   float z;         // altitude, m
   float vx, vy;    // velocity in the plane, m/s
   float speed;     // magnitude of horizontal velocity, m/s
   float dir;       // heading (flight direction), radians
   uint8_t state;   // state-machine state (0..4, as in DZ3)
};

// PKT_TARGET --- current position of a target (the target may be moving)
struct TargetPos
{
   uint8_t id;   // target index
   float x, y;   // current target position, m
};

// PKT_AMMO --- ammo configuration (sent once at startup)
struct AmmoCfg
{
   char name[16];     // e.g. "VOG-17"
   float mass;        // mass (m)
   float drag;        // drag coefficient (d)
   float lift;        // lift coefficient (l)
   float hitRadius;   // hit radius, m
   uint8_t nTargets;  // number of targets in the mission
};

// PKT_RESULT --- verdict (return channel on the hardware)
struct Result
{
   uint8_t hit;         // 1 = hit, 0 = miss
   uint8_t targetId;    // which target (or 0xFF)
   float miss_m;        /// miss distance, m
   uint32_t drop_t_ms;  // when the drop was triggered, milliseconds
};

// PKT_CONTROL --- control command for the drone (student sends to the checker each tick)
// Normalized values; the checker multiplies them by the drone's physical limits (maxAccel, maxTurnRate).
struct Control
{
   float accel;     // acceleration along the heading, [-1..1] (1 = full throttle, -1 = brake)
   float turnRate;  // turn rate, [-1..1] (1 = max left, -1 = right)
};


// PKT_CONFIG --- mission parameters from config (the checker sends
// them to the student once at start, like AMMO).
struct DroneCfg
{
   float attackSpeed;      // max drone speed, m/s
   float accelerationPath; // distance to accelerate to attackSpeed, m (acceleration = v^2/(2*path))
   float angularSpeed;     // max angular turn rate, rad/s
   float turnThreshold;    // turn angle threshold, rad
   float timeStep;         // simulation step, s
   float timeScale;        // simulation speed multiplier (1 = real time; set by the checker argument)
};

#pragma pack(pop)

// ---- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) ----
inline uint16_t crc16(const uint8_t* data, size_t len)
{
   uint16_t crc = 0xFFFF;
   for (size_t i = 0; i < len; ++i)
   {
      crc ^= (uint16_t)data[i] << 8;
      for (int b = 0; b < 8; ++b)
         crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
   }
   return crc;
}

// Pack a frame into the buffer out (returns the number of bytes written).
// out must be >= 6 + payloadLen.
inline size_t encode(uint8_t type, const void* payload, uint8_t payloadLen, uint8_t* out)
{
   out[0] = MAGIC0;
   out[1] = MAGIC1;
   out[2] = type;
   out[3] = payloadLen;
   if (payloadLen && payload) std::memcpy(out + 4, payload, payloadLen);
   uint16_t c = crc16(out + 2, (size_t)payloadLen + 2); // по TYPE+LEN+payload
   out[4 + payloadLen]     = (uint8_t)(c & 0xFF);
   out[4 + payloadLen + 1] = (uint8_t)(c >> 8);
   return (size_t)payloadLen + 6;
}

// Incremental parser: feed it bytes; when a complete valid frame is ready
// feed() returns true. It preserves state between calls --- convenient for
// reading from UART in chunks.

struct Parser
{
   enum { S_M0, S_M1, S_TYPE, S_LEN, S_PAYLOAD, S_CRC0, S_CRC1 } st = S_M0;
   uint8_t type = 0, len = 0, idx = 0;
   uint8_t buf[260];
   uint16_t crc_rx = 0;

   // Returns true when a complete valid frame has been assembled.
   // type/payload/payloadLen --- output values (valid only when true).
   bool feed(uint8_t byte, uint8_t& outType, uint8_t* outPayload, uint8_t& outLen)
   {
      switch (st)
      {
      case S_M0: if (byte == MAGIC0) st = S_M1; break;
      case S_M1: st = (byte == MAGIC1) ? S_TYPE : S_M0; break;
      case S_TYPE: type = byte; st = S_LEN; break;
      case S_LEN: len = byte; idx = 0; st = len ? S_PAYLOAD : S_CRC0; break;
      case S_PAYLOAD:
         buf[idx++] = byte;
         if (idx >= len) st = S_CRC0;
         break;
      case S_CRC0: crc_rx = byte; st = S_CRC1; break;
      case S_CRC1:
      {
         crc_rx |= (uint16_t)byte << 8;
         st = S_M0;
         // Recompute CRC16 over TYPE+LEN+payload
         uint8_t tmp[262];
         tmp[0] = type; tmp[1] = len;
         std::memcpy(tmp + 2, buf, len);
         if (crc16(tmp, (size_t)len + 2) == crc_rx)
         {
            outType = type; outLen = len;
            std::memcpy(outPayload, buf, len);
            return true;
         }
         break; // corrupted data --- frame discarded, resynchronizing
      }
      }
      return false;
   }
};

} // namespace dlink

#endif // DRONE_LINK_H