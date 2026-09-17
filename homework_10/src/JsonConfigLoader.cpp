#include "common/Debug.h"
#include "core/JsonConfigLoader.h"
#include "dto/AmmoParams.h"
#include "json.hpp"
#include <cstring>
#include <fstream>
#include <string>

using json = nlohmann::json;

bool CJsonConfigLoader::loadAmmoFile(const std::string &filename)
{
   if (filename.empty())
   {
      showError("Filename is empty");
      return false;
   }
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
      showError("The data array is empty");
      return false;
   }

   for (std::size_t i=0; i < n; ++i)
   {
      const json &item = data[i];
      std::pair<std::string, AmmoParams> tmp_pair;
      if (!item.contains("name") || !item["name"].is_string())
      {
         showError("Missing or invalid 'name' field; skipping element");
         continue;
      }
      
      if (item.contains("name") && item["name"].is_string())
      {
         tmp_pair.first = item["name"].get<std::string>();
      }
      // numeric fields - accept any number (integer or float).
      // JSON values like "lift": 0  or  "lift": 1  are integers, not floats,
      // and is_number_float() returns false for them
      if (item.contains("mass") && (item["mass"].is_number()))
      {
         tmp_pair.second.mass = item["mass"].get<float>();
      }
      if (item.contains("drag") && (item["drag"].is_number()))
      {
         tmp_pair.second.drag = item["drag"].get<float>();
      }
      if (item.contains("lift") && (item["lift"].is_number()))
      {
          tmp_pair.second.lift = item["lift"].get<float>();
      }
      auto insert_result = m_AmmoTable.insert(tmp_pair);
      if (!insert_result.second)
      {
         showError("A munition with name \""+  tmp_pair.first +"\" already exists; skipping");
      }
   }
   return !m_AmmoTable.empty();
}

bool  CJsonConfigLoader::loadConfigFile(const std::string &filename)
{
   if (filename.empty())
   {
      showError("Filename is empty");
      return false;
   }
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
   if (!data.contains("ammo") || !data["ammo"].is_string() || m_AmmoTable.empty())
   {
      showError("Missing or invalid \"ammo\" field in config.");
      return false;
   }
   std::string ammoName = data["ammo"].get<std::string>();
   auto it = m_AmmoTable.find(ammoName);
   if (it != m_AmmoTable.end())
   {
      droneCfg.ammunition = it->second;
   }
   else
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
      if (sim.contains("physicsTimeStep") && sim["physicsTimeStep"].is_number())
      {
         droneCfg.physicsTimeStep = sim["physicsTimeStep"].get<float>();
      }
      if (sim.contains("timeScale") && sim["timeScale"].is_number())
      {
         droneCfg.timeScale = sim["timeScale"].get<float>();
      }
      if (sim.contains("targetTimeStep") && sim["targetTimeStep"].is_number())
      {
         droneCfg.targetTimeStep = sim["targetTimeStep"].get<float>();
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
