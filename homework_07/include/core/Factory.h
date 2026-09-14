#ifndef FACTORY_H
#define FACTORY_H

// Forward declarations
class IBallisticSolver;
class ITargetProvider;
class IConfigLoader;

namespace BallisticSolver { enum SolverType : int; }
namespace TargetProvider  { enum ProviderType : int ; }
namespace ConfigLoader    { enum LoaderType: int; }


IBallisticSolver* createSolver(BallisticSolver::SolverType type);
ITargetProvider*  createProvider(TargetProvider::ProviderType type, const char* param, double TS);
IConfigLoader*    createLoader(ConfigLoader::LoaderType type, const char* configFile,
                               const char* ammoFile);

#endif // FACTORY_H
