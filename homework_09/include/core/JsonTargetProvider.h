#ifndef JSONTARGETPROVIDER_H
#define JSONTARGETPROVIDER_H

#include "dto/Coord.h"
#include "dto/Target.h"
#include "interfaces/ITargetProvider.h"
#include <string>
#include <vector>

class CJsonTargetProvider : public ITargetProvider
{
private:
   std::vector <std::vector <Coord>> v_Trajectories;
   std::vector <Target> v_Targets;
   std::size_t nTimeSteps        {0};
   double      arrayTimeStep     {0.1};
   int         currentIdx        {0};
   int         prevIdx           {-1};
   bool        bIsValid          {false};
   bool loadFromFile(const std::string &strFilename);
public:
   CJsonTargetProvider(const std::string &strFilename, double arrayTimeStep)
   {
      v_Trajectories.clear();
      v_Targets.clear();
      this->arrayTimeStep = arrayTimeStep;
      if (loadFromFile(strFilename))
      {
         bIsValid = true;
      }
   }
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
   virtual Target getTarget(int index) const override 
                           { return v_Targets.at(static_cast<std::size_t>(index)); }
};

#endif // JSONTARGETPROVIDER_H