#ifndef JSONTARGETPROVIDER_H
#define JSONTARGETPROVIDER_H

#include "interfaces/ITargetProvider.h"
#include <cstddef>                         // std::size_t
#include <vector>

class CJsonTargetProvider : public ITargetProvider
{
private:
   std::vector <std::vector <Coord>> v_Trajectories;
   std::vector <Target>              v_Targets;
   std::size_t nTimeSteps        {0};
   double      arrayTimeStep     {0.1};
   int         currentIdx        {0};
   int         prevIdx           {-1};
   bool        bIsValid          {false};
   bool loadFromFile(const char* szFilename);
public:
   CJsonTargetProvider(const char* szFilename, double arrayTimeStep);
   ~CJsonTargetProvider() override;
   CJsonTargetProvider(const CJsonTargetProvider&) = delete;
   CJsonTargetProvider& operator=(const CJsonTargetProvider&) = delete;
   CJsonTargetProvider(CJsonTargetProvider&&) = delete;
   CJsonTargetProvider& operator=(CJsonTargetProvider&&) = delete;
   
   bool isValid() const { return bIsValid; }

   inline void updateTimeStep(double dTS) { arrayTimeStep = dTS; }

   void update(double simTime) override;
   virtual int getTargetCount()   const override { return static_cast<int>(v_Targets.size()); }
   virtual int getTimeStepCount() const override { return static_cast<int>(nTimeSteps); }
   virtual Target getTarget(int index) const override;
};

#endif // JSONTARGETPROVIDER_H