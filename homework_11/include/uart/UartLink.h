#ifndef UARTLINK_H
#define UARTLINK_H

#include "link/drone_link.h"
#include <termios.h>
#include <unistd.h>
#include <cstdint>
#include <string>

// Thin wrapper over the serial port + incremental parser
// dlink::Parser. Opens the port in RAW/non-blocking mode (O_NONBLOCK),
// preserves the parser state between poll() calls.
//
// Non-blocking is chosen intentionally: in the reactive loop (without a separate
// reader thread) read() must not block if the checker hasn't sent anything yet.
class CUartLink
{
public:
   CUartLink() = default;
   ~CUartLink();

   CUartLink(const CUartLink&)            = delete;
   CUartLink& operator=(const CUartLink&) = delete;

   // dev: "/tmp/ttyA" (simulation, with socat) or "/dev/ttyAMA1" (board).
   bool open(const std::string& dev, speed_t baud = B115200);
   void close();
   bool isOpen() const { return m_fd >= 0; }

   // Read everything accumulated in the port and feed it to the parser.
   // Calls onFrame(type, payload, len) for each assembled valid frame.
   // Returns the number of frames assembled (0 -- no data or no complete frame yet;
   // this is normal for a non-blocking port).
   template <typename FrameHandler>
   int poll(FrameHandler&& onFrame)
   {
      if (m_fd < 0) return 0;

      uint8_t raw[256];
      int n = ::read(m_fd, raw, sizeof(raw));
      if (n <= 0) return 0; // EAGAIN when there's no data yet -- this is expected

      int frames = 0;
      uint8_t type, len, payload[260];
      for (int i = 0; i < n; ++i)
      {
         if (m_parser.feed(raw[i], type, payload, len))
         {
            onFrame(type, payload, len);
            ++frames;
         }
      }
      return frames;
   }

   // Pack and send a single frame. Returns false -- if the port is closed or
   // write() wrote less than the entire frame.
   bool send(uint8_t type, const void* payload, uint8_t payloadLen);

   // Convenient wrappers for specific payload types (DTOs from drone_link.h).
   template <typename T>
   bool sendStruct(uint8_t type, const T& value)
   {
      static_assert(sizeof(T) <= 255, "payload must fit in one byte length");
      return send(type, &value, static_cast<uint8_t>(sizeof(T)));
   }

private:
   int           m_fd {-1};
   dlink::Parser m_parser {};
};

#endif // UARTLINK_H