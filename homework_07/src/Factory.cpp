#include "core/Factory.h"
#include "core/AnalyticalSolver.h"
#include "core/JsonConfigLoader.h"
#include "core/JsonTargetProvider.h"

IBallisticSolver* createSolver(BallisticSolver::SolverType type)
{
   switch (type) 
   {
      case BallisticSolver::ANALYTICAL:
         return new CAnalyticalSolver();
      default:
         return nullptr;
   }
}

ITargetProvider* createProvider(TargetProvider::ProviderType type, const char* param, double TS)
{
   switch (type) 
   {
      case TargetProvider::JSON:
      {
         auto* p = new CJsonTargetProvider(param, TS);
         if (!p->isValid())
         {
            delete p;
            return nullptr;
         }
         return p;

      }
      default:
         return nullptr;
   }
}

IConfigLoader* createLoader(ConfigLoader::LoaderType type, const char* configFile,
                            const char* ammoFile)
{
   switch (type) 
   {
      case ConfigLoader::JSON:
      {
         auto* p = new CJsonConfigLoader(configFile, ammoFile);
         if (!p->isValid())
         {
            delete p;
            return nullptr;
         }
         return p;
      }
      default:
         return nullptr;
   }
}