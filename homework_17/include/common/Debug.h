#ifndef DEBUG_H
#define DEBUG_H
#include <iostream>
#include <string>

#ifndef ENABLE_LOG
   #define ENABLE_LOG 1
#endif
#ifndef ENABLE_DEBUG
   #define ENABLE_DEBUG 0
#endif

#if ENABLE_LOG
   #define LOG(msg)   do { std::cerr << "[LOG] "   << msg << std::endl; } while (0)
#else
   #define LOG(msg)   ((void)0)
#endif

#if ENABLE_DEBUG
   #define DEBUG(msg) do { std::cerr << "[DEBUG] " << msg << std::endl; } while (0)
#else
   #define DEBUG(msg) ((void)0)
#endif

inline void showError(const std::string &strErrorMessage)
{
   LOG("ERROR!\n");
   if (!strErrorMessage.empty())
   {
      LOG(strErrorMessage);
   }
   LOG("The input data is invalid. Please restart the program with correct data.\n");
}

#endif // DEBUG_H