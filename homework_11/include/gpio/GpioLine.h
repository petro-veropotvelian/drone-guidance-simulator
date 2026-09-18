#ifndef GPIOLINE_H
#define GPIOLINE_H

#include <string>

// Forward declarations — the <gpiod.h> header remains only in the .cpp
// so that including the interface doesn't pull libgpiod into everyone
// who only reads the interface.

struct gpiod_chip;
struct gpiod_line_request;

// Wrapper over a single GPIO output using the libgpiod v2.x C API.
//
// WARNING: libgpiod v1.x and v2.x have completely different, incompatible C APIs.
// Debian trixie and newer (and therefore recent Raspberry Pi OS) already ship v2;
// Ubuntu 24.04 LTS is still on v1. Check the version before porting to another
// distribution: `dpkg -l | grep libgpiod`.
// Used for the two protocol lines of HW11:
//   START -- set to 1 immediately at start and keep held;
//   DROP  -- a short pulse (50–100 ms) at the moment of release.
class CGpioLine
{
public:
   CGpioLine() = default;
   ~CGpioLine();

   CGpioLine(const CGpioLine&)            = delete;
   CGpioLine& operator=(const CGpioLine&) = delete;

   // chipPath: "gpiochip0" or the full path "/dev/gpiochip0" ---
   // both forms are accepted; "/dev/" is added automatically.

   bool requestOutput(const std::string& chipPath, unsigned lineNum,
                      const std::string& consumer = "drone");

   void set(bool high);
   void pulse(unsigned microseconds = 80000);

   void release();

private:
   gpiod_chip*         m_chip    {nullptr};
   gpiod_line_request* m_request {nullptr};
   unsigned            m_offset  {0};
};

#endif // GPIOLINE_H