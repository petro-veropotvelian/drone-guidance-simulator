#ifndef ICONFIGLOADER_H
#define ICONFIGLOADER_H

#include "dto/DroneConfig.h"

namespace ConfigLoader
{
   enum LoaderType : int
   {
      TEXT_FILE,
      JSON,
      UNKNOWN
   };
}

class IConfigLoader
{
public:
   virtual DroneConfig getConfig()   const = 0;
   virtual double getArrayTimeStep() const  = 0;
   virtual ~IConfigLoader(){}
};
#endif // ICONFIGLOADER_H