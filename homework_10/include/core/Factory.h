#ifndef FACTORY_H
#define FACTORY_H

#include <memory>
#include <string>

// Forward declarations
class IBallisticSolver;
class ITargetProvider;
class IConfigLoader;

namespace BallisticSolver { enum SolverType  : int; }
namespace TargetProvider  { enum ProviderType : int; }
namespace ConfigLoader    { enum LoaderType  : int; }

std::unique_ptr<IBallisticSolver> 
                              createSolver(BallisticSolver::SolverType type);

std::unique_ptr<ITargetProvider>
                              createProvider(TargetProvider::ProviderType type,
                                             const std::string &param, double TS);

std::unique_ptr<IConfigLoader>
                              createLoader(ConfigLoader::LoaderType type,
                                           const std::string &configFile,
                                           const std::string &ammoFile);

#endif // FACTORY_H
