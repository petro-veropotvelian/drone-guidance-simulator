#ifndef JSONCONFIGLOADER_H
#define JSONCONFIGLOADER_H

#include "dto/AmmoParams.h"
#include "dto/DroneConfig.h"
#include "interfaces/IConfigLoader.h"
#include <map>
#include <string>

class CJsonConfigLoader : public IConfigLoader
{
private:
   std::map<std::string, AmmoParams> m_AmmoTable;
   DroneConfig droneCfg      {};
   double      arrayTimeStep {0.0};
   bool        bIsValid      {false};

   bool loadAmmoFile(const std::string &filename);
   bool loadConfigFile(const std::string &filename);
public:
   CJsonConfigLoader(const std::string &configFile, const std::string &ammoFile)
   {
      m_AmmoTable.clear();
      // Order is important! First read the ammo, and than - config
      if (loadAmmoFile(ammoFile) && loadConfigFile(configFile))
      {
         bIsValid = true;
      }
   }
   ~CJsonConfigLoader() override
   {
   }
   CJsonConfigLoader(const CJsonConfigLoader&) = delete;
   CJsonConfigLoader& operator=(const CJsonConfigLoader&) = delete;
   CJsonConfigLoader(CJsonConfigLoader&&) = delete;
   CJsonConfigLoader& operator=(CJsonConfigLoader&&) = delete;

   bool isValid() const { return bIsValid; }
   DroneConfig getConfig() const override { return droneCfg; }
   double getArrayTimeStep() const override { return arrayTimeStep; }
};

#endif // JSONCONFIGLOADER_H