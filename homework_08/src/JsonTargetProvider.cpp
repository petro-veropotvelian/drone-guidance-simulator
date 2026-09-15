#include "common/Debug.h"
#include "core/JsonTargetProvider.h"
#include "dto/Coord.h"     // complete types needed here: the vectors are
#include "dto/Target.h"    // constructed, cleared and indexed in this .cpp
#include "json.hpp"
#include <cstddef>
#include <fstream>

using json = nlohmann::json;

CJsonTargetProvider::CJsonTargetProvider(const char* szFilename, double arrayTimeStep)
{
   v_Trajectories.clear();
   v_Targets.clear();
   this->arrayTimeStep = arrayTimeStep;
   if (loadFromFile(szFilename))
   {
      bIsValid = true;
   }
}

CJsonTargetProvider::~CJsonTargetProvider()
{
}

Target CJsonTargetProvider::getTarget(int index) const
{
   return v_Targets.at(static_cast<std::size_t>(index));
}
 
bool CJsonTargetProvider::loadFromFile(const char* szFilename)
{
   std::ifstream in(szFilename);
   if (!in.is_open())
   {
      showError(std::string("Cannot open input file: ") + szFilename);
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
   const int nIdx = static_cast<int>(simTime / arrayTimeStep);
   const int nFixed = (nIdx >= static_cast<int>(nTimeSteps)) ? 
                       static_cast<int>(nTimeSteps - 1) : nIdx;
   if (nFixed == currentIdx && prevIdx != -1) return; // nothing has changed
   prevIdx = currentIdx;
   currentIdx = nFixed;
   for (std::size_t i=0; i < v_Targets.size(); ++i)
   {


      v_Targets.at(i).currCoord = v_Trajectories.at(i).at(currentIdx);
      if (prevIdx >=0 && currentIdx != prevIdx)
      {
         v_Targets.at(i).prevCoord = v_Trajectories.at(i).at(prevIdx);
         const Coord d = v_Targets.at(i).currCoord - v_Targets.at(i).prevCoord;
         const float dt = static_cast<float>((currentIdx - prevIdx) * arrayTimeStep);
         v_Targets.at(i).speed     = d.magnitude() / dt;
         v_Targets.at(i).direction = std::atan2(d.y, d.x);
         v_Targets.at(i).hasMotion = true;
      }
   }
}

