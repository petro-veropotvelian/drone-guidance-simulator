#ifndef JSONTARGETPROVIDER_H
#define JSONTARGETPROVIDER_H

//#include "dto/Coord.h"
//#include "dto/Target.h"
#include "interfaces/ITargetProvider.h"
#include <cstddef>                           // std::size_t

struct Coord;
struct Target;

class CJsonTargetProvider : public ITargetProvider
{
private:
   Coord**     pTrajectories     {nullptr};
   Target*     pCurrentSnapshot  {nullptr};
   std::size_t nTargets          {0};
   std::size_t nTimeSteps        {0};
   double      arrayTimeStep     {0.1};
   int         currentIdx        {0};
   int         prevIdx           {-1};
   bool        bIsValid          {false};
   bool loadFromFile(const char* szFilename);
public:
   CJsonTargetProvider(const char* szFilename, double arrayTimeStep)
   {
      this->arrayTimeStep = arrayTimeStep;
      if (loadFromFile(szFilename))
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
   virtual int getTargetCount() const override { return static_cast<int>(nTargets); } 
   virtual Target getTarget(int index) const override { return pCurrentSnapshot[index]; }
};

#endif // JSONTARGETPROVIDER_H