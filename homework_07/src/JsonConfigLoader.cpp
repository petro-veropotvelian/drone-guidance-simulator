#include "common/Debug.h"
#include "core/JsonConfigLoader.h"
#include "json.hpp"
#include <cstring>
#include <fstream>

using json = nlohmann::json;

CJsonConfigLoader::CJsonConfigLoader(const char* configFile, const char* ammoFile)
{
   // Order is important! First read the ammo, and than - config
   if (loadAmmoFile(ammoFile) && loadConfigFile(configFile))
   {
      bIsValid = true;
   }
}

CJsonConfigLoader::~CJsonConfigLoader()
{
   delete [] pAmmoArray;
}

bool CJsonConfigLoader::loadAmmoFile(const char* filename)
{
   std::fstream in(filename);
   if (!in.is_open())
   {
      showError(std::string("Cannot open input file: ") + filename);
      return false;
   }
   json data;
   try 
   {
      in >> data;
   }
   catch (const std::exception &e) 
   {
      showError(std::string("JSON parse error: ") + e.what());
      return false;
   }
   if (!data.is_array())
   {
      showError("Top-level JSON must be an array");
      return false;
   }
   std::size_t n = data.size();
   if (n == 0) 
   {
      return false;
   }
   AmmoParams* pTmp = new AmmoParams[n];
   for (std::size_t i=0; i < n; ++i)
   {
      const json &item = data[i];
      if (item.contains("name") && item["name"].is_string())
      {
         std::string str = item["name"].get<std::string>();
         std::strncpy(pTmp[i].name, str.c_str(), AMMO_NAME_MAX - 1);
         pTmp[i].name[AMMO_NAME_MAX-1] = '\0';
      }
      // numeric fields - accept any number (integer or float).
      // JSON values like "lift": 0  or  "lift": 1  are integers, not floats,
      // and is_number_float() returns false for them
      if (item.contains("mass") && (item["mass"].is_number()))
      {
         pTmp[i].mass = item["mass"].get<float>();
      }
      if (item.contains("drag") && (item["drag"].is_number()))
      {
         pTmp[i].drag = item["drag"].get<float>();
      }
      if (item.contains("lift") && (item["lift"].is_number()))
      {
         pTmp[i].lift = item["lift"].get<float>();
      }
   }
   pAmmoArray = pTmp;
   nAmmoCount = n;
   return true;
}

bool  CJsonConfigLoader::loadConfigFile(const char* filename)
{
   std::ifstream in(filename);
   if (!in.is_open())
   {
      showError(std::string("Cannot open input file: ") + filename);
      return false;
   }
   json data;
   try
   {
      in >> data;
   }
   catch (const std::exception &e)
   {
      showError(std::string("JSON parse error: ") + e.what());
      return false;
   }
   // Top-level checks
   if (!data.contains("drone") || !data["drone"].is_object())
   {
      showError("Missing or invalid \"drone\" object in config.");
      return false;
   }
   // Read drone block
   const json &dr = data["drone"];
   // position
   if (dr.contains("position") && dr["position"].is_object())
   {
      const json &pos = dr["position"];
      if (pos.contains("x") && pos["x"].is_number())
      {
         droneCfg.startPos.x = pos["x"].get<float>();
      }
      if (pos.contains("y") && pos["y"].is_number())
      {
         droneCfg.startPos.y = pos["y"].get<float>();
      }
   }
   // scalar fields (accept integer or float)
   if (dr.contains("altitude") && dr["altitude"].is_number())
   {
      droneCfg.altitude = dr["altitude"].get<float>();
   }
   if (dr.contains("initialDirection") && dr["initialDirection"].is_number())
   {
      droneCfg.initialDir = dr["initialDirection"].get<float>();
   }
   if (dr.contains("attackSpeed") && dr["attackSpeed"].is_number())
   {
      droneCfg.attackSpeed = dr["attackSpeed"].get<float>();
   }

   if (dr.contains("accelerationPath") && dr["accelerationPath"].is_number())
   {
      droneCfg.accelPath = dr["accelerationPath"].get<float>();
   }
   if (dr.contains("angularSpeed") && dr["angularSpeed"].is_number())
   {
      droneCfg.angularSpeed = dr["angularSpeed"].get<float>();
   }
   if (dr.contains("turnThreshold") && dr["turnThreshold"].is_number())
   {
      droneCfg.turnThreshold = dr["turnThreshold"].get<float>();
   }
   // ammo name: find in ammoArray and copy parameters
   if (!data.contains("ammo") || !data["ammo"].is_string() || !pAmmoArray || nAmmoCount == 0)
   {
      showError("Missing or invalid \"ammo\" field in config.");
      return false;
   }
   std::string ammoName = data["ammo"].get<std::string>();
   bool found = false;
   for (std::size_t i = 0; i < nAmmoCount; ++i)
   {
      // safe C-string compare (ammoArray[i].name is null-terminated)
      if (std::strncmp(pAmmoArray[i].name, ammoName.c_str(), AMMO_NAME_MAX) == 0)
      {
         // copy the matched AmmoParams into outConfig.ammuntion
         std::strncpy(droneCfg.ammunition.name, pAmmoArray[i].name, AMMO_NAME_MAX - 1);
         droneCfg.ammunition.name[AMMO_NAME_MAX - 1] = '\0';
         droneCfg.ammunition.mass = pAmmoArray[i].mass;
         droneCfg.ammunition.drag = pAmmoArray[i].drag;
         droneCfg.ammunition.lift = pAmmoArray[i].lift;
         found = true;
         break;
      }
   }
   if (!found)
   {
      showError(std::string("Ammo specified in config not found in ammo array: ") + ammoName);
      return false;
   }
   // simulation block
   if (data.contains("simulation") && data["simulation"].is_object())
   {
      const json &sim = data["simulation"];
      if (sim.contains("timeStep") && sim["timeStep"].is_number())
      {
         droneCfg.simTimeStep = sim["timeStep"].get<float>();
      }
      if (sim.contains("hitRadius") && sim["hitRadius"].is_number())
      {
         droneCfg.hitRadius = sim["hitRadius"].get<float>();
      }
   }
   // targetArrayTimeStep (top-level)
   if (data.contains("targetArrayTimeStep") && data["targetArrayTimeStep"].is_number())
   {
      arrayTimeStep = data["targetArrayTimeStep"].get<float>();
   }
   if (arrayTimeStep <= 0.0)
   {

      showError(std::string("Field targetArrayTimeStep must be > 0.0"));
      return false;
   }
   return true;
}
