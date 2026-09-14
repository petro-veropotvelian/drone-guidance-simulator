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

int main(int argc, char*argv[])
{
   IConfigLoader* loader = createLoader(ConfigLoader::JSON, "config.json", "ammo.json");
   if (!loader)
   {
      return 1;
   }
   DroneConfig cnfg = loader->getConfig();
   //AmmoParams* ammo = loader->getAmmoParams();
   ITargetProvider* targets = createProvider(TargetProvider::JSON, "targets.json", loader->getArrayTimeStep());
   IBallisticSolver* solver = createSolver(BallisticSolver::ANALYTICAL);
   CMissionProcessor mission(solver, targets, loader);
   mission.init();
   while (mission.hasNext())
   {
      MissionStep msnStp = mission.step();
      std::cout << "Target " << msnStp.targetIdx << " at " << msnStp.target.currCoord
               << " -> drop " << msnStp.dropPt.dropPoint
               << " (flightTime = " << msnStp.dropPt.ammoFlightTime << " s)\n";
   }
   delete solver;
   delete targets;
   delete loader;
   std::cout << "Done." << std::endl;
   return 0;
}