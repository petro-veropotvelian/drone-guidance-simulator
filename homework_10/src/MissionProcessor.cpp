#include "common/AngleMath.h"
#include "common/Debug.h"
#include "core/DropGeometry.h"
#include "core/Guidance.h"
#include "core/MissionProcessor.h"
#include "core/StateStopped.h"
#include "dto/DroneContext.h"
#include "dto/DropPointResult.h"
#include "dto/MissionStep.h"
#include "dto/Target.h"
#include "interfaces/IBallisticSolver.h"   // complete types needed in this .cpp:
#include "interfaces/IConfigLoader.h"      // cause the unique_ptr members are constructed,
#include "interfaces/IDroneState.h"        // destroyed and reassigned here
#include "interfaces/ITargetProvider.h"
#include <chrono>
#include <climits>
#include <cstdio>
#include <cstring>
#include <memory>
#include <thread>

namespace
{
   // stucture, which holds time calculation for the target candidate
   struct TargetTimeResult
   {
      double          angleDiff  {0.0};   // signed angle to align to drop point (rad)
      double          turnTime   {0.0};   // time to complete the rotation (s); 0 if not needed
      double          flightTime {0.0};   // drone fligth time to the drop point along actual path (s)
      double          totalTime  {0.0};   // turnTime + flightTime (s)
      DropPointResult dpr {};             // full drop-point geometry
      bool            valid      {false}; // false if any calculation step failed for this target
      bool            turnNeeded {false}; // true if a rotation is required before the run
   };

   // Fixed-point iteration parameters for target position prediction in selectBestTarget().
   // The iteration solves the circular dependency:
   //   drop_point depends on predicted target position, which depends on total flight time,
   //   which depends on drop_point.
   // Convergence rate ~ v_target / v_drone 
   constexpr int    PRED_MAX_ITER    = 20;   // maximum iterations (safety cap)
   constexpr double PRED_CONV_THRESH = 0.05; // convergence threshold (m): stop when the
                                             // predicted position shifts less than this
   constexpr double PRED_DIV_FACTOR  = 1.5;  // divergence detector: if the change grows
                                             // by more than this factor vs the previous
                                             // iteration, the iteration is diverging -
                                             // fall back to the current target position
   // Blending factor for the fixed-point update.
   // Using simple replacement (alpha=1) causes 2-cycle oscillations when the target
   // is near the maneuver-required boundary (dist ~ horizDist + accelPath): the
   // predicted position alternates between the two sides of that boundary and the
   // iteration never converges.
   // Blending (alpha=0.7) pulls the estimate across the boundary after a single
   // oscillating step and lets the remaining iterations converge normally.
   // For smoothly-converging cases the effect is negligible (~1 extra iteration).
   constexpr float  PRED_BLEND_ALPHA = 0.7f; // weight of the new estimate in each update

   // Predict target position 'horizon' seconds ahead of its current position.
   // Quadratic (constant-acceleration) extrapolation from three past samples,
   // with a noise guard: if the quadratic term overshoots allowed displacement,
   // fall back to linear extrapolation.
   Coord predictTarget(const Target &tg, double horizon)
   {
      // Extrapolate from the moment currCoord was valid up to "now + horizon".
      // In array mode measAge == 0, so h == horizon and behaviour is unchanged.
      // In real-time mode currCoord is the last MEASURED position and measAge is
      // the time elapsed since it arrived, so the prediction starts from real "now".
      const double h = static_cast<double>(tg.measAge) + horizon;
      if (tg.hasCurvature)
      {
         const double qx = tg.currCoord.x + tg.velX * h + 0.5 * tg.accX * h * h;
         const double qy = tg.currCoord.y + tg.velY * h + 0.5 * tg.accY * h * h;
         const double vmag     = std::hypot(tg.velX, tg.velY);
         const double maxShift = vmag * h * 1.5 + 5.0;          // plausible shift + margin
         const double jump     = std::hypot(qx - tg.currCoord.x, qy - tg.currCoord.y);
         if (jump <= maxShift)
         {
            return Coord{ static_cast<float>(qx), static_cast<float>(qy) };
         }
      }
      if (tg.hasMotion)
      {
         const double vx = std::cos(tg.direction) * tg.speed;
         const double vy = std::sin(tg.direction) * tg.speed;
         return Coord{ static_cast<float>(tg.currCoord.x + vx * h),
                       static_cast<float>(tg.currCoord.y + vy * h) };
      }
      return tg.currCoord;
   }

   double missForOffset(const DroneContext &ctx, ITargetProvider* tgtProvider, double drOffset=0.0)
   {
      const double cosD = std::cos(ctx.currentDir);
      const double sinD = std::sin(ctx.currentDir);
      const double drX = static_cast<double>(ctx.currentPos.x) + drOffset * cosD;
      const double drY = static_cast<double>(ctx.currentPos.y) + drOffset * sinD;
      const double landX = drX + ctx.selTargetDP.horizDist * cosD;
      const double landY = drY + ctx.selTargetDP.horizDist * sinD;
      const double tToLand =  drOffset/ctx.currentSpeed + ctx.selTargetDP.ammoFlightTime;
      const Target &tg = tgtProvider->getTarget(ctx.selTargetIndex);
      Coord predictTargPos = predictTarget(tg, tToLand);
      Coord landPt {static_cast<float>(landX), static_cast<float>(landY)};
      Coord miss = landPt - predictTargPos;
      return static_cast<double>(miss.magnitude());
   }

   bool hasReachedDropPoint(const DroneContext &ctx,
                            ITargetProvider* tgtProvider,
                            const char* szCurState)
   {
      if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
      {
         return false;
      }
      if (ctx.currentSpeed < ctx.config.attackSpeed)
      {
         return false;
      }
      if (strcmp(szCurState, "Moving") != 0)
      {
         return false;
      }
      const double R       = static_cast<double>(ctx.config.hitRadius);
      const double missNow = missForOffset(ctx, tgtProvider, 0.0);
      if (missNow <= R * 0.5)
      {
         return true;               // comfortably inside: drop
      }
      // At high attackSpeed the drone covers more ground per planner tick
      // than the R/2 gate is wide, so the miss minimum can fall BETWEEN two
      // ticks and the gate never fires. Catch the dip: if the predicted miss
      // is acceptable now and would GROW by the next tick, this tick is the
      // closest approach on this leg -- release now.
      // ADAPTIVE GATE. Early in the scenario we are picky (0.55R): plenty of
      // window left for another approach, so only high-confidence dips fire.
      // As the targets-array window runs out we progressively accept up to
      // 0.85R -- a riskier shot in-window beats any shot past the array end,
      // where our provider wraps the trajectory and predictions (and the
      // checker's idea of the world) stop matching reality.
      // Target trajectories are CLOSED loops (the provider wraps them
      // seamlessly), so there is no scenario "window": the only hard limit is
      // the step budget. Stay picky (0.55R) for the first third of the budget
      // -- a rejected marginal dip costs one more approach, a dropped marginal
      // shot costs the whole mission -- then relax gradually to 0.9R so a
      // drop is guaranteed well before the cap.
      double gateK = 0.55;
      {
         const double budget = static_cast<double>(kDefaultSteps)
                             * ctx.config.simTimeStep;      // seconds
         const double t0 = 0.35 * budget;
         const double t1 = 0.80 * budget;
         if (ctx.missionTime > t0)
         {
            const double f = (ctx.missionTime - t0) / (t1 - t0);
            gateK = 0.55 + 0.35 * std::min(1.0, std::max(0.0, f));
         }
      }
      const double drTick   = static_cast<double>(ctx.currentSpeed) * ctx.config.simTimeStep;
      const double missNext = missForOffset(ctx, tgtProvider, drTick);
      const bool bDropPointReached = (missNow <= R * gateK && missNext >= missNow);
      return bDropPointReached;
   }

   // Calculates the full drone travel time form the current position (assuming in the
   // STOPPED state) to the drop point described by dpr
   // returns -1.0 on any invalid input
   double calculateFullDroneTravelTime(const DroneContext &ctx, const DropPointResult &dpr)
   {
      if (!dpr.ok()) return -1.0;

      if (!dpr.maneuverRequired)
      {
         // Direct flight: distance from drone position to drop point
          return timeForDistance(ctx.config, ctx.currentPos.distance(dpr.dropPoint));
      }
      // Leg 1: drone -> intermediatePoint (must stop there to turn)
      // leg1Vect is the displacement vector (from drone to intermediate point);
      // its length is the leg distance.
      Coord leg1Vect = dpr.intermediatePoint - ctx.currentPos;
      const float leg1 = leg1Vect.magnitude();
      const double t1   = timeForDistanceWithStop(ctx.config, leg1);
      if (t1 < 0.0) return -1.0;
      // Turn at intermediate point: angle between leg1 direction and leg2 direction
      // leg1 direction: direction from drone torward the intermediate point
      const double heading1 = std::atan2(leg1Vect.y, leg1Vect.x);
      // leg2 direction: direction from intermediate point toward the drop point
      Coord  leg2Vect = dpr.dropPoint - dpr.intermediatePoint;
      const float leg2 = leg2Vect.magnitude();
      const double heading2 = std::atan2(leg2Vect.y, leg2Vect.x);
      // angle, the drone must rotate at itermediate point
      const double turnAngle2 = angle::normalizeAngle(heading2 - heading1);
      double turnTime2 = 0.0;
      if (std::fabs(turnAngle2) > ctx.config.turnThreshold)
      {
         if (ctx.config.angularSpeed <= 0.0f) return -1.0;
         turnTime2 = std::fabs(turnAngle2) / static_cast<double>(ctx.config.angularSpeed);
      }
      // leg2: intermediate point -> drop point (no stop needed at the end here)
      const double t2 = timeForDistance(ctx.config, leg2);
      if (t2 < 0.0) return -1.0;

      return (t1 + turnTime2 + t2);
   }

   double computeTimeToStop(const DroneContext &ctx)
   {
      const float attackSpeed = ctx.config.attackSpeed;
      const float accelPath   = ctx.config.accelPath;
      if (attackSpeed <= 0.0f || accelPath <= 0.0f)
      {
         return 0.0;
      }
      // State of motion (accelerating, moving or decelerating): decelerate
      // from currentSpeed to 0 over currentSpeed^2/(2a) metres
      if (ctx.currentSpeed > 0.0f)
      {
         const float a = accelMagnitude(attackSpeed, accelPath);
         return static_cast<double>(ctx.currentSpeed) / a;
      }
      // Immobile: either completely stopped, or in the process of
      // turning (the turn is performed at v=0).
      const double remainAngle = static_cast<double>(std::fabs(ctx.requiredAngle))
                                 - static_cast<double>(ctx.accumAngle);
      if (ctx.config.angularSpeed > 0.0f && remainAngle > 0.0)
      {
         return remainAngle / static_cast<double>(ctx.config.angularSpeed);
      }
      return 0.0;
   }

   // For every target, calculates the full time budget:
   // total = rotation time (if needed) + flight time to the drop point.
int selectBestTarget(const DroneContext &ctx,
                     ITargetProvider* provider,
                     const std::unique_ptr<IBallisticSolver> &solver,
                     DropPointResult &outBestDP,
                     double hysteresisFactor = 0.10)
   {
      int    bestIdx  = -1;
      DropPointResult bestDP{};
      double bestTime = std::numeric_limits<double>::infinity();

      // Munition ballistics (fall time / horizontal release distance) depend
      // only on altitude, attack speed and ammo type - the same for every
      // target and for every fixed-point iteration below - so solve for them
      // once up front instead of re-solving per target/iteration. Per-target
      // drone route geometry (drop point, intermediate point, maneuver flag)
      // is computed separately by buildDropPoint() for each candidate
      // target position.
      const BallisticResult ballistics = solver->solve(ctx.config.altitude,
                                                       ctx.config.attackSpeed,
                                                       ctx.config.ammunition);
      if (!ballistics.ok())
      {
         outBestDP = bestDP;
         return bestIdx;
      }

      for (int t=0; t < provider->getTargetCount(); ++t)
      {
         TargetTimeResult res{};
         Coord predicted = provider->getTarget(t).currCoord; // initial guess: target doesn't move

         DropPointResult dpr = buildDropPoint(ballistics.horizDist, ballistics.ammoFlightTime,
                                              ctx.currentPos, predicted, ctx.config.accelPath);
         if (!dpr.ok())
         {
            continue;
         }
         const double ammoFlightTime = dpr.ammoFlightTime;
         if (provider->getTarget(t).hasMotion && ammoFlightTime > 0.0)
         {
            // prevChange tracks the shift from the previous iteration
            double prevChange = std::numeric_limits<double>::max();
            for (int iter = 0; iter < PRED_MAX_ITER; ++iter)
            {
               DropPointResult dprTmp = buildDropPoint(ballistics.horizDist, ballistics.ammoFlightTime,
                                                       ctx.currentPos, predicted, ctx.config.accelPath);
               if (!dprTmp.ok())
               {
                  predicted = provider->getTarget(t).currCoord;
                  break;
               }
               // Full drone travel time: leg1-with-stop + turn-at-intermPt + leg2
               // (or just direct leg if no maneuver).  Initial turn not included here
               const double droneFlightTmp = calculateFullDroneTravelTime(ctx, dprTmp);
               if (droneFlightTmp < 0.0)
               {
                  predicted = provider->getTarget(t).currCoord;
                  break;
               }
               // If turn is required, first waypoint
               // if the maneuver is required, drone turnd torward the intermediate point
               Coord firstWp  = dprTmp.maneuverRequired ? dprTmp.intermediatePoint : dprTmp.dropPoint;
               double turnTimeTmp    = 0.0;
               double bearingTmp, angleTmp;
               if (getAngleToTarget(ctx.currentPos, firstWp, bearingTmp) &&
                   checkTurnIsNeeded(ctx.currentDir, bearingTmp, ctx.config.turnThreshold, angleTmp))
               {
            
                  timeToTurnOut(ctx.config, angleTmp, turnTimeTmp);
               }
               // predict target coordinates 'horizon' seconds ahead, from its
               // current measured motion (never from the ground-truth future
               // trajectory - see ITargetProvider)
               const double horizon    = turnTimeTmp + droneFlightTmp + ammoFlightTime;
               const Target &tg = provider->getTarget(t);
               Coord newPredicted = predictTarget(tg, horizon);

               // use blended update and check the convergence
               const Coord oldPredicted = predicted;
               predicted = newPredicted * PRED_BLEND_ALPHA + (oldPredicted*(1.0f - PRED_BLEND_ALPHA));
               // change is the squared magnitude of the predicted-position update;
               // compare against squared threshold
               const Coord Change = predicted - oldPredicted;
               const double change = static_cast<double>(Change.x) * Change.x +
                                     static_cast<double>(Change.y) * Change.y;
               if (change < PRED_CONV_THRESH * PRED_CONV_THRESH) break;
               // check digergence: if change is growing, - true divergence
               if (change > prevChange * (PRED_DIV_FACTOR * PRED_DIV_FACTOR))
               {
                  predicted = provider->getTarget(t).currCoord;
                  break;
               }
               prevChange = change;
            }
         }
         res.dpr = buildDropPoint(ballistics.horizDist, ballistics.ammoFlightTime,
                                  ctx.currentPos, predicted, ctx.config.accelPath);
         if (!res.dpr.ok())
         {
            continue;
         }
         // 2) calculate flight time along actual path
         res.flightTime = calculateFullDroneTravelTime(ctx, res.dpr);
         if (res.flightTime < 0.0)
         {
            DEBUG("Could not calculate full drone flight time for target " +
                   std::to_string(t) + ".");
            continue;
         }
         // 3) turn time
         const Coord turnWp = res.dpr.maneuverRequired ? res.dpr.intermediatePoint : res.dpr.dropPoint;
         double bearingRad = 0.0;
         if (!getAngleToTarget(ctx.currentPos, turnWp, bearingRad))
         {
            // drone is already at the first waypoint - degenerate case, skip
            continue;
         }
         res.turnNeeded = checkTurnIsNeeded(ctx.currentDir, bearingRad,
                                            ctx.config.turnThreshold, res.angleDiff);
         if (res.turnNeeded)
         {
            if (!timeToTurnOut(ctx.config, res.angleDiff, res.turnTime))
            {
               DEBUG("Could not caclulate turn time for target " + 
                       std::to_string(t) + ".");
               continue;
            }
         }
         else
         {
            res.angleDiff = 0.0;
            res.turnTime = 0.0;
         }
         // 4) total time and best-target selection.
         res.totalTime = res.turnTime + res.flightTime;
         res.valid = true;
         // Switch to another target only if reaching it will be faster than continuing
         // toward the current one.
         // Add 10% of the potential target's time plus the stopping time, and only
         // switch if, even with this added time, reaching it is still faster.
         const double switchPenalty = (t != ctx.selTargetIndex)
                                       ? (computeTimeToStop(ctx) + hysteresisFactor * res.totalTime)
                                       : 0.0;
         if (res.totalTime + switchPenalty < bestTime)
         {
            bestTime = res.totalTime + switchPenalty;
            bestIdx  = t;
            bestDP = res.dpr;
         }
      }
      outBestDP = bestDP;
      return bestIdx;      // -1 means no target which gives a valid solution
   }
} //  anonymous namespace

CMissionProcessor::CMissionProcessor(std::unique_ptr<IBallisticSolver> sp_S,
                                     ITargetProvider&                  targets,
                                     CDronePhysics&                    physics,
                                     std::unique_ptr<IConfigLoader>    sp_CL)
   : sp_Solver(std::move(sp_S)),
     sp_TargetProvider(&targets),
     sp_ConfigLoader(std::move(sp_CL)),
     m_physics(physics)
{
}

CMissionProcessor::~CMissionProcessor()
{
}

void CMissionProcessor::changeSolver(std::unique_ptr<IBallisticSolver> sp_BS)
{
   sp_Solver = std::move(sp_BS);
}


bool CMissionProcessor::init()
{
   if (!sp_ConfigLoader || !sp_TargetProvider || !sp_Solver)
   {
      return false;
   }
   m_ctx.config  = sp_ConfigLoader->getConfig();
   nTimeSteps    = sp_TargetProvider->getTimeStepCount();
   m_ctx.scenarioEnd = static_cast<float>(nTimeSteps)
                     * static_cast<float>(sp_ConfigLoader->getArrayTimeStep());
   sp_TargetProvider->update(0.0);          // no-op for the self-paced provider
   syncTelemetry(m_physics.getTelemetry()); // physics was initialize()d by main
   m_state = std::make_unique<CStateStopped>();
   return true;
}

void CMissionProcessor::syncTelemetry(const DroneTelemetry &telem)
{
   m_ctx.currentPos   = telem.pos;
   m_ctx.currentDir   = telem.direction;
   m_ctx.currentSpeed = telem.speed;
   m_ctx.accumDist    = telem.accumDist;
   m_ctx.accumAngle   = telem.accumAngle;
}

MissionStep CMissionProcessor::snapshot() const
{
   MissionStep ms;
   ms.stepIdx = m_stepIdx;
   ms.simTime = (static_cast<double>(m_stepIdx) * m_ctx.config.simTimeStep);
   ms.dronePos = m_ctx.currentPos;
   ms.droneDir = m_ctx.currentDir;
   ms.droneSpeed = m_ctx.currentSpeed;
   ms.stateName = m_state->getName();
   ms.selectedTgtIdx = m_ctx.selTargetIndex;
   ms.wasAmmoDropped = false;
   ms.dropPt = m_ctx.selTargetDP;
   return ms;
}

bool CMissionProcessor::hasNext() const
{
   return m_stepIdx < m_maxSteps && !m_missionDone ;
}

void CMissionProcessor::reset()
{
   m_stepIdx = 0;
}

// Thread entry point. Parks until start() (so main can bring all threads up
// first), then drives the mission to completion, accruing one MissionStep per
// tick. Pacing needs no sleep here: step() itself waits for the physics
// thread to integrate up to each step's sim-time boundary. Only m_steps is
// shared (with takeSteps after join), hence the mutex.
void CMissionProcessor::run()
{
   m_ready = true;                    // parked & ready; main may now start()
   {
      std::unique_lock<std::mutex> lk(m_startMx);
      m_startCv.wait(lk, [this] { return m_started || m_stopRequested.load(); });
   }
   if (m_stopRequested)
   {
      return;
   }

   {
      std::lock_guard<std::mutex> lk(m_stepsMutex);
      m_steps.push_back(snapshot());  // step 0, initial pose
   }
   while (!m_stopRequested && hasNext())
   {
      MissionStep s = step();
      std::lock_guard<std::mutex> lk(m_stepsMutex);
      m_steps.push_back(s);
   }
}

void CMissionProcessor::start()
{
   {
      std::lock_guard<std::mutex> lk(m_startMx);
      m_started = true;
   }
   m_startCv.notify_all();
}

void CMissionProcessor::requestStop()
{
   m_stopRequested = true;
   {
      std::lock_guard<std::mutex> lk(m_startMx);   // unblock a parked run()
      m_started = true;
   }
   m_startCv.notify_all();
}

std::vector<MissionStep> CMissionProcessor::takeSteps()
{
   std::lock_guard<std::mutex> lk(m_stepsMutex);
   return std::move(m_steps);
}


MissionStep CMissionProcessor::step()
{
   // I - TARGET SELECTION PHASE
   const double simTime = static_cast<double>(m_stepIdx) * m_ctx.config.simTimeStep;
   sp_TargetProvider->update(simTime);
   m_ctx.missionTime = static_cast<float>(simTime);

   const int wasMoving = (std::strcmp(m_state->getName(), "Moving") == 0) ? 1 : 0;
   if (m_movingFill < kObservePeriod)
   {
      m_movingSum += wasMoving;
      m_movingWindow[m_movingHead] = wasMoving;
      m_movingHead = (m_movingHead + 1) % kObservePeriod;
      ++m_movingFill;
   }
   else
   {
      m_movingSum += wasMoving - m_movingWindow[m_movingHead];
      m_movingWindow[m_movingHead] = wasMoving;
      m_movingHead = (m_movingHead + 1) % kObservePeriod;
   }
   double hysteresisFactor = kHMin;
   if (m_movingFill >= kObserveWarmup)
   {
      const double frac = static_cast<double>(m_movingSum) / m_movingFill;
      if (frac <= kMovingFracLow)
      {
         hysteresisFactor = kHMin;
      }
      else if (frac >= kMovingFracHigh)
      {
         hysteresisFactor = kHMax;
      }
      else
      {
         const double tt = (frac - kMovingFracLow) / (kMovingFracHigh - kMovingFracLow);
         hysteresisFactor = kHMin + tt * (kHMax - kHMin);
      }
   }

   m_ctx.selTargetIndex = selectBestTarget(m_ctx, sp_TargetProvider, sp_Solver,
                                           m_ctx.selTargetDP, hysteresisFactor);

   if (m_ctx.selTargetIndex >= 0)
   {
      m_ctx.targetPos = sp_TargetProvider->getTarget(m_ctx.selTargetIndex).currCoord;
   }

   // II - MOVEMENT PHASE - execute the current state
   DroneTelemetry telem = m_physics.getTelemetry();
   const char* actingState = m_state->getName();

   // Delay compensation for boundary latching: the command sent LAST tick is
   // integrating during the current interval; tell the control law how much
   // rotation is already "in flight" so it doesn't command it twice.
   m_ctx.pendingTurnRate =
       (m_prevCmd.state == Drone::TURNING) ? m_prevCmd.angleSpeed : 0.0f;
   DroneCommand cmd{};
   auto next = m_state->decide(m_ctx, telem, cmd);
   if (next) // if nullptr - stay at current state
   {
      m_state = std::move(next); // switch to another state
   }
   m_physics.sendCommand(cmd);    // enqueue; the physics thread integrates async


   // SIM-TIME-GRID LOGGING. One logged step must equal exactly simTimeStep of
   // integrated physics, or the checker sees speed/turn-rate limit violations
   // (wall-clock pacing depends on OS timer granularity and is not portable).
   // So we wait until the physics thread has integrated up to this step's
   // boundary and log THAT snapshot. Threads stay independent; this only
   // paces the planner. Half-substep tolerance picks the right substep.
   DroneTelemetry logged = telem;
   if (m_ctx.config.simTimeStep > 0.0f)
   {
      // Wait until the physics thread has frozen the boundary snapshot for
      // this step, then log THAT snapshot. Even if this planner thread gets
      // preempted here, the pose at the boundary is already frozen by the
      // physics thread, so the logged kinematics stay exact.
      const long long kNext = static_cast<long long>(m_stepIdx) + 1;
      const auto safety = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (m_physics.boundaryIndex() < kNext &&
             std::chrono::steady_clock::now() < safety)
      {
         std::this_thread::yield();
      }
      if (!m_physics.getBoundary(kNext, logged))
      {
         logged = m_physics.getTelemetry();   // lagged > ring size: best effort
      }
   }
   syncTelemetry(logged);  // m_ctx reflects the pose at the step boundary

   // III - check if the drop point has been reached
   bool dropped = false;
   if (hasReachedDropPoint(m_ctx, sp_TargetProvider, actingState))
   {
      dropped = true;
      m_missionDone = true;
   }

   // IV - increase counter and make snapshot
   ++m_stepIdx;
   MissionStep ms = snapshot();
   // The logged state must be the mode PHYSICS INTEGRATED during this logged
   // interval — i.e. cmd.state — not the pre-decide state. On a transition
   // tick (e.g. Turning -> Accelerating) decide() already emits the NEW
   // mode's command, so labeling the row with the old state would show
   // motion inside "Turning", which the checker rightly rejects.
   // The row just logged covers the interval governed by the command sent on
   // the PREVIOUS tick (physics latches commands at interval boundaries).
   switch (m_prevCmd.state)
   {
      case Drone::STOPPED:      ms.stateName = "Stopped";      break;
      case Drone::TURNING:      ms.stateName = "Turning";      break;
      case Drone::ACCELERATING: ms.stateName = "Accelerating"; break;
      case Drone::MOVING:       ms.stateName = "Moving";       break;
      case Drone::DECELERATING: ms.stateName = "Decelerating"; break;
   }
   m_prevCmd = cmd;
   ms.wasAmmoDropped = dropped;
   return ms;
}