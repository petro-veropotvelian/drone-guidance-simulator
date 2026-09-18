#include "gpio/GpioLine.h"
#include <gpiod.h>
#include <unistd.h>
#include <cstdio>

CGpioLine::~CGpioLine()
{
   release();
}

bool CGpioLine::requestOutput(const std::string& chipPath, unsigned lineNum,
                              const std::string& consumer)
{
   release();
   m_offset = lineNum;

   std::string path = chipPath;
   if (path.rfind("/dev/", 0) != 0)
   {
      path = "/dev/" + path;
   }

   m_chip = gpiod_chip_open(path.c_str());
   if (!m_chip)
   {
      std::perror(("gpiod_chip_open(" + path + ")").c_str());
      return false;
   }

   gpiod_line_settings* settings = gpiod_line_settings_new();
   if (!settings)
   {
      std::perror("gpiod_line_settings_new");
      release();
      return false;
   }
   gpiod_line_settings_set_direction(settings, GPIOD_LINE_DIRECTION_OUTPUT);
   gpiod_line_settings_set_output_value(settings, GPIOD_LINE_VALUE_INACTIVE);

   gpiod_line_config* lineCfg = gpiod_line_config_new();
   if (!lineCfg)
   {
      std::perror("gpiod_line_config_new");
      gpiod_line_settings_free(settings);
      release();
      return false;
   }
   const unsigned int offsets[1] = { lineNum };
   if (gpiod_line_config_add_line_settings(lineCfg, offsets, 1, settings) < 0)
   {
      std::perror("gpiod_line_config_add_line_settings");
      gpiod_line_config_free(lineCfg);
      gpiod_line_settings_free(settings);
      release();
      return false;
   }

   gpiod_request_config* reqCfg = gpiod_request_config_new();
   if (reqCfg)
   {
      gpiod_request_config_set_consumer(reqCfg, consumer.c_str());
   }

   m_request = gpiod_chip_request_lines(m_chip, reqCfg, lineCfg);

   if (reqCfg) gpiod_request_config_free(reqCfg);
   gpiod_line_config_free(lineCfg);
   gpiod_line_settings_free(settings);

   if (!m_request)
   {
      std::perror("gpiod_chip_request_lines");
      release();
      return false;
   }
   return true;
}

void CGpioLine::set(bool high)
{
   if (m_request)
   {
      gpiod_line_request_set_value(m_request, m_offset,
                                   high ? GPIOD_LINE_VALUE_ACTIVE
                                        : GPIOD_LINE_VALUE_INACTIVE);
   }
}

void CGpioLine::pulse(unsigned microseconds)
{
   if (!m_request) return;
   set(true);
   usleep(microseconds);
   set(false);
}

void CGpioLine::release()
{
   if (m_request)
   {
      gpiod_line_request_release(m_request);
      m_request = nullptr;
   }
   if (m_chip)
   {
      gpiod_chip_close(m_chip);
      m_chip = nullptr;
   }
}