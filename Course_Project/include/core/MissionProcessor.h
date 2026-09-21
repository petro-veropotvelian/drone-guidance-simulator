#ifndef MISSIONPROCESSOR_H
#define MISSIONPROCESSOR_H

#include "core/DronePhysics.h"
#include "dto/DroneContext.h"
#include "dto/DroneTelemetry.h"
#include "dto/EnhancedAlgoParams.h"
#include "dto/MissionStep.h"
#include <memory>
#include <vector>

// Forward declarations
class IBallisticSolver;
class ITargetProvider;
class IConfigLoader;
class IDroneState;

// number of simulation steps
static constexpr int kMinSteps     = 5000;      // minimum
static constexpr int kMaxStepsCap  = 20000;     // maximum
static constexpr int kDefaultSteps = 10000;     // default

class CMissionProcessor
{
private:
   std::unique_ptr<IBallisticSolver> sp_Solver;
   ITargetProvider*                  sp_TargetProvider;   // non-owning (owned by main)
   std::unique_ptr<IConfigLoader>    sp_ConfigLoader;
   int m_maxSteps {kDefaultSteps};
   int nTimeSteps {0};
   int m_stepIdx  {0}; // step counter
   bool m_missionDone {false};
   DroneContext   m_ctx;
   CDronePhysics& m_physics;                 // non-owning (owned by main)
   std::unique_ptr<IDroneState> m_state;
   std::vector<MissionStep>     m_steps;     // accrued by the thread

   // Copies the kinematic snapshot out of m_physics into m_ctx so the
   // existing target-selection / drop-check code keeps reading from m_ctx
   // unchanged
   void syncTelemetry(const DroneTelemetry& telem);
public:
   CMissionProcessor(std::unique_ptr<IBallisticSolver> sp_S,
                     ITargetProvider&                  targets,
                     CDronePhysics&                    physics,
                     std::unique_ptr<IConfigLoader>    sp_CL,
                     const EnhancedAlgoParams* pEAP = nullptr);
   ~CMissionProcessor();

   bool init();
   // true while there are remaining time steps to process
   bool hasNext() const;
   MissionStep step();  // iterates targets within a time step, advances time step when all targets done
   MissionStep snapshot() const; // returns current state; doesn't modify anything
   void reset();


   void run();                                  // drives the mission to completion
   std::vector<MissionStep> takeSteps();        // move out the accrued steps

   inline bool IsMissionDone() const { return m_missionDone; }

};
#endif // MISSIONPROCESSOR_H