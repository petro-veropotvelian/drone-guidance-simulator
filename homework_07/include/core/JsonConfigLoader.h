#ifndef JSONCONFIGLOADER_H
#define JSONCONFIGLOADER_H

#include "dto/DroneConfig.h"                 // droneCfg is a by-value member -> complete type required
#include "interfaces/IConfigLoader.h"        // base class -> complete type required
#include <cstddef>                           // std::size_t

class CJsonConfigLoader : public IConfigLoader
{
private:
   AmmoParams* pAmmoArray    {nullptr};
   std::size_t nAmmoCount    {0};
   DroneConfig droneCfg      {};
   double      arrayTimeStep {0.0};
   bool        bIsValid      {false};

   bool loadAmmoFile(const char* filename);
   bool loadConfigFile(const char* filename);
public:
   CJsonConfigLoader(const char* configFile, const char* ammoFile);
   ~CJsonConfigLoader() override;

   CJsonConfigLoader(const CJsonConfigLoader&) = delete;
   CJsonConfigLoader& operator=(const CJsonConfigLoader&) = delete;
   CJsonConfigLoader(CJsonConfigLoader&&) = delete;
   CJsonConfigLoader& operator=(CJsonConfigLoader&&) = delete;

   bool isValid() const { return bIsValid; }
   DroneConfig getConfig() const override { return droneCfg; }  
   double getArrayTimeStep() const override { return arrayTimeStep; }            
};

#endif // JSONCONFIGLOADER_H