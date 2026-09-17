#include "core/Factory.h"
#include "core/AnalyticalSolver.h"
#include "core/JsonConfigLoader.h"
#include "core/JsonTargetProvider.h"
#include "core/TableSolver.h"
#include "interfaces/IBallisticSolver.h"
#include <memory>
#include <string>

std::unique_ptr<IBallisticSolver> createSolver(BallisticSolver::SolverType type)
{
   switch (type)
   {
      case BallisticSolver::ANALYTICAL:
         return std::make_unique<CAnalyticalSolver>();
      case BallisticSolver::TABLE:
      {
         auto ptr = std::make_unique<CTableSolver>("ballistic_table.txt");
         if (!ptr->isValid())
         {
            return nullptr;
         }
         return ptr;
      }
      default:
         return nullptr;
   }
}

std::unique_ptr<ITargetProvider> createProvider(TargetProvider::ProviderType type, const std::string &param, double TS)
{
   switch (type)
   {
      case TargetProvider::JSON:
      {
         auto ptr = std::make_unique<CJsonTargetProvider>(param, TS);
         if (!ptr->isValid())
         {
            return nullptr;
         }
         return ptr;
      }
      default:
         return nullptr;
   }
}

std::unique_ptr<IConfigLoader> createLoader(ConfigLoader::LoaderType type,
                                            const std::string &configFile,
                                            const std::string &ammoFile)
{
   switch (type)
   {
      case ConfigLoader::JSON:
      {
         auto ptr = std::make_unique<CJsonConfigLoader>(configFile, ammoFile);
         if (!ptr->isValid())
         {
            return nullptr;
         }
         return ptr;
      }
      default:
         return nullptr;
   }
}