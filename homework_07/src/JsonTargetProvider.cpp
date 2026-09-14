#include "common/Debug.h"
#include "core/JsonTargetProvider.h"
#include "json.hpp"
#include <cstddef>
#include <fstream>

using json = nlohmann::json;

CJsonTargetProvider::~CJsonTargetProvider()
{
   if (pTrajectories)
   {
      for (std::size_t i=0; i<nTargets; ++i)
      {
         delete [] pTrajectories[i];
      }
      delete [] pTrajectories;
   }
   delete [] pCurrentSnapshot;  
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
   Coord** tmp = new Coord* [n_trgt];
   // initialize pointers to nullptr for safe cleanup
   for (std::size_t i = 0; i < n_trgt; ++i) tmp[i] = nullptr;
   for (std::size_t i=0; i < n; ++i)
   {
      const json &tobj = data["targets"][i];
      if (!tobj.contains("positions") || !tobj["positions"].is_array())
      {
         // cleanup already allocated rows
         for (std::size_t k = 0; k < n_trgt; ++k)
         {
            delete [] tmp[k];
         }
         delete [] tmp;
         showError("Each target must contain a \"positions\" array.");
         return false;
      }
      std::size_t nPos = tobj["positions"].size();
      if (nPos == 0 || n_tmstps != nPos)
      {
         for (std::size_t k = 0; k < n_trgt; ++k)
         {
            delete [] tmp[k];
         }
         delete [] tmp;
         return false;
      }
      tmp[i] = new Coord[n_tmstps];
      // allocate row: timeSteps entries
      for (std::size_t j = 0; j < nPos; ++j)
      {
         const json &item = tobj["positions"][j];
         if (item.contains("x") && item["x"].is_number())
         {
            tmp[i][j].x = item["x"].get<float>();
         }
         if (item.contains("y") && item["y"].is_number())
         {
            tmp[i][j].y = item["y"].get<float>();
         }
      }
   }
   pTrajectories    = tmp;
   nTargets         = n_trgt;
   nTimeSteps       = n_tmstps;
   pCurrentSnapshot = new Target[n_trgt];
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
   for (std::size_t i=0; i < nTargets; ++i)
   {
      Target& t = pCurrentSnapshot[i];
      t.currCoord = pTrajectories[i][currentIdx];
      if (prevIdx >=0 && currentIdx != prevIdx)
      {
         t.prevCoord = pTrajectories[i][prevIdx];
         const Coord d = t.currCoord - t.prevCoord;
         const float dt = static_cast<float>((currentIdx - prevIdx) * arrayTimeStep);
         t.speed     = d.magnitude() / dt;
         t.direction = std::atan2(d.y, d.x);
         t.hasMotion = true;
      }
   }
}

