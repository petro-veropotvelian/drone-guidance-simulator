#include "core/MissionJsonWriter.h"
#include "json.hpp"
#include <cstddef>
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

   double trajectoryLength = 0.0;
   for (std::size_t i = 1; i < steps.size(); ++i)
   {
      trajectoryLength += steps[i].dronePos.distance(steps[i-1].dronePos);
   }
   if (!steps.empty() && trajectoryLength > 1e-6)
   {
      const double straightLine = steps.front().dronePos.distance(steps.back().dronePos);
      //root["pathEfficiency"] = (trajectoryLength > 1e-6) ? (strightLine/trajectoryLength) : 0.0;
      double eff = straightLine / trajectoryLength;
      if (eff > 1.0) eff = 1.0;
      root["pathEfficiency"] = eff; // suppress float rounding noise in Coord::distance()
   }

   json arr = json::array();
   for (const MissionStep &s : steps)
   {
      json js;
      js["position"]    = { {"x", s.dronePos.x}, {"y", s.dronePos.y} };
      js["targetPosition"] = { {"x", s.targetPos.x}, {"y", s.targetPos.y} };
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