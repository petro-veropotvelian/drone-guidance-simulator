#include "common/Debug.h"
#include "core/JsonTargetProvider.h"
#include "dto/Coord.h"
#include "json.hpp"
#include <cmath>
#include <cstddef>
#include <fstream>
#include <string>

using json = nlohmann::json;

CJsonTargetProvider::~CJsonTargetProvider()
{
}

bool CJsonTargetProvider::loadFromFile(const std::string &strFilename)
{
   std::ifstream in(strFilename);
   if (!in.is_open())
   {
      showError(std::string("Cannot open input file: ") + strFilename);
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
   std::size_t n_trgt = 0, n_tmstps = 0;
   if (data.contains("targetCount") && (data["targetCount"].is_number_integer()))
   {
      n_trgt = data["targetCount"].get<std::size_t>();
   }
   if (data.contains("timeSteps") && (data["timeSteps"].is_number_integer()))
   {
      n_tmstps = data["timeSteps"].get<std::size_t>();
   }
   if (!data.contains("targets") || !data["targets"].is_array())
   {
      showError("The \"targets\" element in the JSON file must be an array.");
      return false;
   }
   std::size_t n = data["targets"].size();
   if (n == 0 || n_trgt != n)
   {
      return false;
   }
   v_Trajectories.resize(n_trgt);
   for (auto & targt : v_Trajectories)
   {
      targt.resize(n_tmstps);
   }
   v_Targets.resize(n_trgt);

   for (std::size_t i=0; i < n_trgt; ++i)
   {
      const json &tobj = data["targets"][i];
      if (!tobj.contains("positions") || !tobj["positions"].is_array())
      {
         showError("Each target must contain a \"positions\" array.");
         return false;
      }
      std::size_t nPos = tobj["positions"].size();
      if (nPos == 0 || n_tmstps != nPos)
      {
         showError("Invalid number of target coordinates (declared count does not match actual count).");
         return false;
      }
      for (std::size_t j = 0; j < nPos; ++j)
      {
         const json &item = tobj["positions"][j];
         Coord tmp;
         if (item.contains("x") && item["x"].is_number())
         {
            tmp.x = item["x"].get<float>();
         }
         if (item.contains("y") && item["y"].is_number())
         {
           tmp.y = item["y"].get<float>();
         }
         v_Trajectories[i][j] = tmp;
      }
   }
   nTimeSteps       = n_tmstps;
   return true;
}

void CJsonTargetProvider::update(double simTime)
{
   const int    n  = static_cast<int>(nTimeSteps);
   const double dt = arrayTimeStep;
   auto sample = [&](const std::vector<Coord> &traj, double t) -> Coord
   {
      const double rawIdx = t / dt;
      const double flr     = std::floor(rawIdx);
      const double frac   = rawIdx - flr;
      int idx0 = static_cast<int>(flr);
      idx0 = ((idx0 % n) + n) % n;                 // floor-mod (handles t < 0)
      const int idx1 = (idx0 + 1) % n;
      const Coord a = traj.at(static_cast<std::size_t>(idx0));
      const Coord b = traj.at(static_cast<std::size_t>(idx1));
      return a + (b - a) * static_cast<float>(frac);
   };
   for (std::size_t i = 0; i < v_Targets.size(); ++i)
   {
      const std::vector<Coord> &traj = v_Trajectories.at(i);
      const Coord p2 = sample(traj, simTime);
      const Coord p1 = sample(traj, simTime - dt);
      const Coord p0 = sample(traj, simTime - 2.0 * dt);
      Target &tg = v_Targets.at(i);
      tg.currCoord     = p2;
      tg.prevCoord     = p1;
      tg.prevPrevCoord = p0;
      // central-difference velocity / acceleration over arrayTimeStep spacing
      tg.velX = static_cast<float>((p2.x - p0.x) / (2.0 * dt));
      tg.velY = static_cast<float>((p2.y - p0.y) / (2.0 * dt));
      tg.accX = static_cast<float>((p2.x - 2.0 * p1.x + p0.x) / (dt * dt));
      tg.accY = static_cast<float>((p2.y - 2.0 * p1.y + p0.y) / (dt * dt));
      tg.hasCurvature = true;
      // node-segment speed/direction kept for the linear fallback
      const int idx   = ((static_cast<int>(std::floor(simTime / dt)) % n) + n) % n;
      const int nextI = (idx + 1) % n;
      const Coord seg = traj.at(static_cast<std::size_t>(nextI)) - traj.at(static_cast<std::size_t>(idx));
      tg.speed     = seg.magnitude() / static_cast<float>(dt);
      tg.direction = std::atan2(seg.y, seg.x);
      tg.hasMotion = true;
   }
}
