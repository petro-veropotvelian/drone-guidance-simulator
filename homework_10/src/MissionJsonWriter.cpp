#include "core/MissionJsonWriter.h"
#include "json.hpp"
#include <fstream>
#include <string>

using json = nlohmann::json;

namespace
{
   int stateCode(const std::string &name)
   {
      if (name == "Stopped")      return 0;
      if (name == "Turning")      return 1;
      if (name == "Accelerating") return 2;
      if (name == "Moving")       return 3;
      if (name == "Decelerating") return 4;
      return -1; // unknown state
   }

}

bool writeMissionJson(const std::vector<MissionStep> &steps, const std::string &path)
{
   json root;
   root["totalSteps"] = steps.size();

   json arr = json::array();
   for (const MissionStep &s : steps)
   {
      json js;
      js["position"]    = { {"x", s.dronePos.x}, {"y", s.dronePos.y} };
      js["direction"]   = s.droneDir;
      js["state"]       = stateCode(s.stateName);
      js["targetIndex"] = s.selectedTgtIdx;
      arr.push_back(js);
   }
   root["steps"] = arr;

   std::ofstream fout(path);
   if (!fout.is_open()) return false;
   fout << root.dump(2);
   return fout.good();
}