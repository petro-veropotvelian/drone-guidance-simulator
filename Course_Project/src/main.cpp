// Homework for the twentieth lesson of the C++ for MilTech course
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include "common/Debug.h"
#include "core/DronePhysics.h"
#include "core/Factory.h"
#include "core/MissionJsonWriter.h"
#include "core/MissionProcessor.h"
#include "dto/DroneConfig.h"
#include "dto/DropPointResult.h"
#include "dto/EnhancedAlgoParams.h"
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

void printUsage()
{
   std::fprintf(stderr,
      "Usage: drone_simulatorCP --algorithm <basic|enhanced> [options]\n\n"
      "Options:\n"
      "  --algorithm <basic|enhanced>    Select algorithm mode (required)\n"
      "  --pursuit-iterations N          Required for enhanced: pursuit iterations (int)\n"
      "  --validation-window M           Required for enhanced: validation window (int)\n"
      "  --validation-tol D              Required for enhanced: validation tolerance (double)\n"
      "  --max-validation-attempts K     Required for enhanced: max validation attempts (int)\n"
      "  --help                          Show this help message\n"
   );
}

void printCLIError()
{
   std::fprintf(stderr, "\nInvalid command-line arguments. Run --help for more information.\n");
}

namespace
{
   constexpr unsigned long kMinPursuitIterations  = 5;
   constexpr unsigned long kMinValidationWindow   = 1;
   constexpr unsigned long kMinValidationAttempts = 1;
}

bool parseArgs(int argc, char* argv[], EnhancedAlgoParams &out)
{
   bool hasAlgorithm             = false;
   bool hasPursuitIterations     = false;
   bool hasValidationWindow      = false;
   bool hasValidationTol         = false;
   bool hasMaxValidationAttempts = false;
   for (int i = 1; i < argc; ++i)
   {
      const std::string a = argv[i];
      auto next = [&](const char* name) -> const char*
      {
         if (i + 1 >= argc)
         {
            std::fprintf(stderr, "Missing value for %s\n", name);
            return nullptr;
         }
         return argv[++i];
      };
      if (a== "--help")
      {
         printUsage();
         return false;
      }
      if (a == "--algorithm")
      {
         hasAlgorithm = true;
         if (auto v = next("--algorithm"))
         {
            if (strcmp(v, "basic") == 0)
            {
               return true;
            }
            else if (strcmp(v, "enhanced") == 0)
            {
               out.enabled = true;
            }
            else
            {
               std::fprintf(stderr, "Error! Invalid argument.\n");
               return false;
            }
         }
         else
         {
            printCLIError();
            return false;
         }
      }
      else if (a == "--pursuit-iterations" && out.enabled)
      { 
         if (auto v = next("--pursuit-iterations"))
         {
            out.pursuitIterations = std::strtoul(v, nullptr, 10);
            hasPursuitIterations = true;
         }
         else
         {
            printCLIError();
            return false;
         }
      }
      else if (a == "--validation-window" && out.enabled)
      {
         if (auto v = next("--validation-window"))
         {
            out.validationWindow = std::strtoul(v, nullptr, 10);
            hasValidationWindow = true;
         }
         else
         {
            printCLIError();
            return false;
         }
      }
      else if (a == "--validation-tol" && out.enabled)
      {
         if (auto v = next("--validation-tol"))
         {
            out.validationTol  = std::stod(v);
            hasValidationTol = true;
         }
         else
         {
            printCLIError();
            return false;
         }
      }
      else if (a == "--max-validation-attempts" && out.enabled)
      {
         if (auto v = next("--max-validation-attempts"))
         {
           out.maxValidationAttempts  = std::strtoul(v, nullptr, 10);
           hasMaxValidationAttempts = true;
         }
         else
         {
            printCLIError();
            return false;
         }
      }
      else
      {
         std::fprintf(stderr, "Unknown argument: %s\n", a.c_str());
         printCLIError();
         return false;
      }
   } // end of for() loop
   if (!hasAlgorithm)
   {
      std::fprintf(stderr, "Error: --algorithm is required.\n");
      return false;
   }
   if (out.enabled &&
       (!hasPursuitIterations || !hasValidationWindow ||
        !hasValidationTol     || !hasMaxValidationAttempts))
   {
      std::fprintf(stderr,
         "Error: --algorithm enhanced requires --pursuit-iterations, "
         "--validation-window, --validation-tol and --max-validation-attempts.\n");
      return false;
   }
   if (out.enabled)
   {
      if (out.pursuitIterations < kMinPursuitIterations)
      {
         std::fprintf(stderr, "Error: --pursuit-iterations must be >= %lu.\n", kMinPursuitIterations);
         return false;
      }
      if (out.validationWindow < kMinValidationWindow || out.validationWindow > out.pursuitIterations)
      {
         std::fprintf(stderr,
               "Error: --validation-window must be between %lu and --pursuit-iterations.\n", kMinValidationWindow);
         return false;
      }
      if (out.validationTol <= 0.0)
      {
         std::fprintf(stderr, "Error: --validation-tol must be > 0.\n");
         return false;
      }
      if (out.maxValidationAttempts < kMinValidationAttempts)
      {
         std::fprintf(stderr, "Error: --max-validation-attempts must be >= %lu.\n", kMinValidationAttempts);
         return false;
      }
   }
   return true;
}

int main(int argc, char* argv[])
{
   EnhancedAlgoParams enhAP;
   if (!parseArgs(argc, argv, enhAP))
   {
      return EXIT_FAILURE;
   }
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
   auto solver = createSolver(BallisticSolver::TABLE);
   if (!solver)
   {
      std::cerr << "Error initializing the object of interface type IBallisticSolver.\n";
      return  ExitCode::EXIT_INITIALIZATION_ERROR;
   }

   const DroneConfig cfg = loader->getConfig();

   // Single-threaded: array-mode scenario data is precomputed, and there is
   // nothing else to overlap physics with, so it is called synchronously,
   // on this same thread, from MissionProcessor::step().
   CDronePhysics physics;
   physics.initialize(cfg, cfg.startPos, cfg.initialDir);

   CMissionProcessor mission(std::move(solver), *inner, physics, std::move(loader), &enhAP);
   if (!mission.init())
   {
      std::cerr << "Failed to initialize Mission Processor.\n";
      return  ExitCode::EXIT_INITIALIZATION_ERROR;
   }

   mission.run();     // drives itself to completion on this thread

   std::vector<MissionStep> v_steps = mission.takeSteps();
   if (mission.IsMissionDone() && !v_steps.empty())
   {
      MissionStep &last = v_steps.back();
      std::cout << "\n*** DROP-OFF POINT REACHED at step " << (last.stepIdx + 1 ) << "\n";
      const double cosD = std::cos(last.droneDir);
      const double sinD = std::sin(last.droneDir);
      const Coord impactPoint = last.dronePos + Coord{static_cast<float>(last.dropPt.horizDist * cosD),
                                                static_cast<float>(last.dropPt.horizDist * sinD)};
                                                const double impactTime = last.simTime + last.dropPt.ammoFlightTime;
      inner->update(impactTime);
      const Coord targetAtImpact = inner->getTarget(last.selectedTgtIdx).currCoord;
      const double realDeviation = impactPoint.distance(targetAtImpact);
      fprintf(stderr, "[chk] tDrop=%.3f x=%.3f y=%.3f dir=%.5f horiz=%.3f tof=%.3f tgt=%d deviation=%.3f\n",
              last.simTime, last.dronePos.x, last.dronePos.y, last.droneDir,
              last.dropPt.horizDist, last.dropPt.ammoFlightTime, last.selectedTgtIdx, realDeviation);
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