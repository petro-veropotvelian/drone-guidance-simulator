// Homework for the twentieth lesson of the C++ for MilTech course
#include <cstdio>
#include <iostream>
#include <memory>
#include <thread>
#include "common/Debug.h"
#include "core/DronePhysics.h"
#include "core/Factory.h"
#include "core/MissionJsonWriter.h"
#include "core/MissionProcessor.h"
#include "core/ThreadSafeTargetProvider.h"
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

   auto inner = createProvider(TargetProvider::JSON, "targets.json", loader->getArrayTimeStep());
   if (!inner)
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

   const DroneConfig cfg = loader->getConfig();

   // HW10 (Phase B+D): main owns the three worker objects AND their threads.
   CDronePhysics             physics;
   physics.initialize(cfg, cfg.startPos, cfg.initialDir);
   CThreadSafeTargetProvider provider(std::move(inner), cfg.targetTimeStep, cfg.timeScale,
                                      [&physics] { return physics.simTime(); });

   CMissionProcessor mission(std::move(solver), provider, physics, std::move(loader));
   if (!mission.init())
   {
      std::cerr << "Failed to initialize Mission Processor.\n";
      return  ExitCode::EXIT_INITIALIZATION_ERROR;
   }

   // Orchestration per the assignment (Table 4):
   //   create all three -> wait until every isThreadReady() -> start() each ->
   //   join(mission) -> stop provider & physics -> join them.
   std::thread providerThread(&CThreadSafeTargetProvider::run, &provider);
   std::thread physicsThread (&CDronePhysics::run,             &physics);
   std::thread missionThread (&CMissionProcessor::run,         &mission);

   while (!provider.isThreadReady() || !physics.isThreadReady() || !mission.isThreadReady())
   {
      std::this_thread::yield();
   }
   provider.start();
   physics.start();
   mission.start();
   missionThread.join();            // the mission drives itself to completion

   provider.requestStop();          // wind down the workers it depended on
   physics.requestStop();
   providerThread.join();
   physicsThread.join();
   
   std::vector<MissionStep> v_steps = mission.takeSteps();
   if (mission.IsMissionDone() && !v_steps.empty())
   {
      MissionStep &last = v_steps.back();
      std::cout << "\n*** DROP-OFF POINT REACHED at step " << (last.stepIdx + 1 ) << "\n";
      fprintf(stderr, "[chk] tDrop=%.3f x=%.3f y=%.3f dir=%.5f horiz=%.3f tof=%.3f tgt=%d\n",
              last.simTime, last.dronePos.x, last.dronePos.y, last.droneDir,
              last.dropPt.horizDist, last.dropPt.ammoFlightTime, last.selectedTgtIdx);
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