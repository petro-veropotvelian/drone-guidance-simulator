#include "uart/UartLink.h"
#include <fcntl.h>
#include <cstdio>

CUartLink::~CUartLink()
{
   close();
}

bool CUartLink::open(const std::string& dev, speed_t baud)
{
   close();

   // O_NONBLOCK: subsequent read() calls return -1/EAGAIN instead of blocking
   // when there's no data (rather than waiting).
   m_fd = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
   if (m_fd < 0)
   {
      perror("open(uart)");
      return false;
   }

   termios tio{};
   if (tcgetattr(m_fd, &tio) != 0)
   {
      perror("tcgetattr");
      close();
      return false;
   }
   cfmakeraw(&tio); // 8N1, no character processing
   cfsetispeed(&tio, baud);
   cfsetospeed(&tio, baud); // speed is the same on both sides!
   tio.c_cflag |= (CLOCAL | CREAD);
   if (tcsetattr(m_fd, TCSANOW, &tio) != 0)
   {
      perror("tcsetattr");
      close();
      return false;
   }

   m_parser = dlink::Parser{}; // clean parser state for a new connection
   return true;
}

void CUartLink::close()
{
   if (m_fd >= 0)
   {
      ::close(m_fd);
      m_fd = -1;
   }
}

bool CUartLink::send(uint8_t type, const void* payload, uint8_t payloadLen)
{
   if (m_fd < 0) return false;

   uint8_t out[6 + 255];
   size_t m = dlink::encode(type, payload, payloadLen, out);
   ssize_t written = ::write(m_fd, out, m);
   return written == static_cast<ssize_t>(m);
}