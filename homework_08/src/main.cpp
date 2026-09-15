// Homework for the fourteenth lesson of the C++ for MilTech course
#include <iostream>
#include "core/Factory.h"
#include "core/MissionProcessor.h"
#include "dto/DroneConfig.h"
#include "dto/DropPointResult.h"
#include "dto/MissionStep.h"
#include "interfaces/IBallisticSolver.h"
#include "interfaces/IConfigLoader.h"
#include "interfaces/ITargetProvider.h"

enum ExitCode { EXIT_OK = 0, EXIT_INPUT_ERROR, EXIT_OUTPUT_ERROR, EXIT_INITIALIZATION_ERROR, EXIT_CALCULATION_ERROR, EXIT_UNKNOWN_ERROR };

int main(int argc, char*argv[])
{
   IConfigLoader* loader = createLoader(ConfigLoader::JSON, "config.json", "ammo.json");
   if (!loader)
   {
      std::cerr << "Error loading configuration.\n";
      return ExitCode::EXIT_INPUT_ERROR;
   }

   ITargetProvider* targets = createProvider(TargetProvider::JSON, "targets.json", loader->getArrayTimeStep());
   if (!targets)
   {
      if (loader)
      {
         delete loader;
      }
      std::cerr << "Error loading targets array.\n";
      return  ExitCode::EXIT_INPUT_ERROR;
   }
   IBallisticSolver* solver = createSolver(BallisticSolver::ANALYTICAL);
   if (!solver)
   {
      if (loader)
      {
         delete loader;
      }
      if (targets)
      {
         delete targets;
      }
      std::cerr << "Error initializing the object of interface type IBallisticSolver.\n";
      return  ExitCode::EXIT_INITIALIZATION_ERROR;
   }
   int nTargets = targets->getTargetCount();
   CMissionProcessor mission(solver, targets, loader);
   if (!mission.init())
   {
      std::cerr << "Failed to initialize Mission Processor.\n";
      return  ExitCode::EXIT_INITIALIZATION_ERROR;
   }

   int nStep = 0;
   while (mission.hasNext())
   {
      MissionStep msnStp = mission.step();
      if (msnStp.targetIdx == 0)
      {
         std::cout << "Step: " << ++nStep << "\n";
      }
      std::cout << "Target " << msnStp.targetIdx << " at " << msnStp.target.currCoord
               << " -> drop " << msnStp.dropPt.dropPoint
               << " (flightTime = " << msnStp.dropPt.ammoFlightTime << " s)\n";
      if (msnStp.targetIdx == (nTargets-1))
      {
         std::cout << std::endl;
      }
   }
   delete solver;
   delete targets;
   delete loader;
   std::cout << "Done." << std::endl;
   return ExitCode::EXIT_OK;
}