// Homework for the eighteenth lesson of the C++ for MilTech course
#include <iostream>
#include <memory>
#include "common/Debug.h"
#include "core/Factory.h"
#include "core/MissionJsonWriter.h"
#include "core/MissionProcessor.h"
#include "dto/DroneConfig.h"
#include "dto/DropPointResult.h"
#include "dto/MissionStep.h"
#include "interfaces/IBallisticSolver.h"
#include "interfaces/IConfigLoader.h"
#include "interfaces/ITargetProvider.h"

enum ExitCode { EXIT_OK = 0, EXIT_INPUT_ERROR, EXIT_OUTPUT_ERROR, EXIT_INITIALIZATION_ERROR, EXIT_CALCULATION_ERROR, EXIT_UNKNOWN_ERROR };

void printMissionStep(const MissionStep &ms)
{
   std::cout << "Step: " << ms.stepIdx << " elaplsed time: " << ms.simTime << " s\n"
             << "Current state: " << ms.stateName << "\n"
             << "Drone position: " << ms.dronePos
             << " Drone direction: "<< ms.droneDir << "\n"
             << "Current drone speed: " << ms.droneSpeed <<"\n"
             << "Selected target index: " << ms.selectedTgtIdx <<"\n"
             << "Drop point coordinats for the selected target:" << ms.dropPt.dropPoint << "\n";
   if (ms.wasAmmoDropped)
   {
      std::cout <<" drop point coordinate: " << ms.dropPt.dropPoint;
   }
   std::cout << std::endl;
}

int main(int /*argc*/, char* /*argv*/[])
{
   auto loader = createLoader(ConfigLoader::JSON, "config.json", "ammo.json");
   if (!loader)
   {
      std::cerr << "Error loading configuration.\n";
      return ExitCode::EXIT_INPUT_ERROR;
   }

   auto targets = createProvider(TargetProvider::JSON, "targets.json", loader->getArrayTimeStep());
   if (!targets)
   {
      std::cerr << "Error loading targets array.\n";
      return  ExitCode::EXIT_INPUT_ERROR;
   }
   auto solver = createSolver(/*BallisticSolver::ANALYTICAL*/BallisticSolver::TABLE);
   if (!solver)
   {
      std::cerr << "Error initializing the object of interface type IBallisticSolver.\n";
      return  ExitCode::EXIT_INITIALIZATION_ERROR;
   }

   CMissionProcessor mission(std::move(solver), std::move(targets), std::move(loader));
   if (!mission.init())
   {
      std::cerr << "Failed to initialize Mission Processor.\n";
      return  ExitCode::EXIT_INITIALIZATION_ERROR;
   }
   std::vector<MissionStep> v_steps;
   v_steps.push_back(mission.snapshot());   // step 0, initial state

   while (mission.hasNext())
   {
      MissionStep s = mission.step();
      v_steps.push_back(s);
   }
   if (mission.IsMissionDone() && !v_steps.empty())
   {
      MissionStep &last = v_steps.back();
      std::cout << "\n*** DROP-OFF POINT REACHED at step " << (last.stepIdx + 1 ) << "\n";
      printMissionStep(last);
   }
   else
   {
      LOG( "-->> FAILED TO HIT ANY OF THE TARGETS WITHIN THE ALLOTTED TIME LIMIT! <<--");
   }
   if (!writeMissionJson(v_steps, "simulation.json"))
   {
      std::cerr << "Failed to write simulation.json\n";
      return ExitCode::EXIT_OUTPUT_ERROR;
   }

   return ExitCode::EXIT_OK;
}