#include "core/DronePhysics.h"
#include "common/AngleMath.h"
#include "core/Guidance.h" // accelMagnitude
#include "dto/DroneCommand.h"
#include "dto/DroneConfig.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>

CDronePhysics::CDronePhysics(double tickPeriod)
: m_tickPeriod(tickPeriod)
{   
}

CDronePhysics::~CDronePhysics()
{
   requestStop();   // the std::thread is owned & joined by main
}

void CDronePhysics::start()
{
   {
      std::lock_guard<std::mutex> lk(m_startMx);
      m_started = true;
   }
   m_startCv.notify_all();   // release the parked run()
}

void CDronePhysics::requestStop()
{
   m_running = false;         // run() exits within one tick period
   {
      std::lock_guard<std::mutex> lk(m_startMx);   // unblock a parked run()
      m_started = true;
   }
   m_startCv.notify_all();
}

void CDronePhysics::run()
{
   using namespace std::chrono;
   const auto period = duration_cast<nanoseconds>(duration<double>(m_tickPeriod));

   // Self-paced real-time thread: every physicsTimeStep/timeScale
   // wall-seconds, drain the command queue (keep the newest command) and
   // integrate ONE physicsTimeStep, then publish a telemetry snapshot. The
   // planner ticks slower (simTimeStep), so ~simTimeStep/physicsTimeStep of
   // these run between planner steps. No barrier: the threads are independent,
   // and the result is (intentionally) non-deterministic.
   DroneCommand current{Drone::STOPPED, 0.0f};

   m_ready = true;                    // parked & ready; main may now start()
   {
      std::unique_lock<std::mutex> lk(m_startMx);
      m_startCv.wait(lk, [this] { return m_started; });
   }
   m_running = true;

   while (m_running)
   {
      const auto tickStart = steady_clock::now();

      step(current);
      publishTelemetry();

      // Freeze the pose at each simTimeStep boundary (planner's logging grid).
      if (m_config.simTimeStep > 0.0f)
      {
         const double tol = 0.5 * static_cast<double>(m_config.physicsTimeStep);
         const long long k = static_cast<long long>(
             std::floor((m_simTime + tol) / m_config.simTimeStep));
         if (k > m_boundaryIdx.load(std::memory_order_relaxed))
         {
            {
               std::lock_guard<std::mutex> lock(m_mutex);
               m_bSnap[k % kBoundaryRing] = telemetry();
               m_bIdx [k % kBoundaryRing] = k;
            }
            m_boundaryIdx.store(k);
            // Latch commands ONLY at interval boundaries: the command sent by
            // the planner at tick n governs exactly the interval [n, n+1], so
            // a logged row never mixes two modes, no matter how the OS
            // schedules the planner within the previous interval.
            while (auto cmd = m_cmdQueue.tryPop())   // keep the newest
            {
               current = *cmd;
            }
         }
      }

      if (m_tickPeriod > 0.0)
      {
         const auto elapsed = steady_clock::now() - tickStart;
         if (elapsed < period)
         {
            std::this_thread::sleep_for(period - elapsed);
         }
      }
   }
}

void CDronePhysics::enterMode(DroneState newMode)
{
   switch (newMode)
   {
      case Drone::ACCELERATING:
         m_accumDist  = 0.0f;
         m_accumAngle = 0.0f;
         m_speed      = 0.0f;
         break;
      case Drone::MOVING:
         m_speed      = m_config.attackSpeed;
         m_accumDist  = 0.0f;
         break;
      case Drone::DECELERATING:
         m_accumDist  = 0.0f;
         break;
      case Drone::TURNING:
         m_accumAngle = 0.0f;
         break;
      case Drone::STOPPED:
         m_speed      = 0.0f;
         break;
      default:
         break;
   }
   m_mode = newMode;
}

void CDronePhysics::initialize(const DroneConfig &cfg, Coord startPos, float initialDir)
{
   m_config     = cfg;
   m_pos        = startPos;
   m_dir        = initialDir;
   m_speed      = 0.0f;
   m_accumDist  = 0.0f;
   m_accumAngle = 0.0f;
   m_mode       = Drone::STOPPED;
   m_simTime    = 0.0;
   m_simTimePub = 0.0;
   // N physics sub-steps per planner tick: simTimeStep / physicsTimeStep (=10).
   m_substepsPerTick = 1;
   if (m_config.physicsTimeStep > 0.0f && m_config.simTimeStep > 0.0f)
   {
      m_substepsPerTick = std::max(1,
         static_cast<int>(std::lround(static_cast<double>(m_config.simTimeStep) /
                                      m_config.physicsTimeStep)));
   }
   
   // real-time pacing: one physics tick every physicsTimeStep/timeScale (wall).
   m_tickPeriod = (m_config.physicsTimeStep > 0.0f && m_config.timeScale > 0.0f)
                     ? static_cast<double>(m_config.physicsTimeStep) / m_config.timeScale
                     : 0.0;
   for (int i = 0; i < kBoundaryRing; ++i)
   {
      m_bIdx[i] = -1;
   }
   m_bSnap[0] = telemetry();
   m_bIdx [0] = 0;
   m_boundaryIdx = 0;    // boundary 0 == initial pose
   publishTelemetry();   // getTelemetry() must return the initial pose before start()
}

void CDronePhysics::step(const DroneCommand &cmd)
{
   if (m_mode != cmd.state)
   {
      enterMode(cmd.state);
   }

   const float dt = (m_config.physicsTimeStep > 0.0f) ? m_config.physicsTimeStep
                                                       : m_config.simTimeStep;
   m_simTime += dt;   // one integrated substep of sim-time

   switch (m_mode)
   {
      case Drone::ACCELERATING: integrateAccelerating(dt);            break;
      case Drone::DECELERATING: integrateDecelerating(dt);            break;
      case Drone::MOVING:       integrateMoving(dt);                  break;
      case Drone::TURNING:      integrateTurning(dt, cmd.angleSpeed); break;
      case Drone::STOPPED:      /* no motion */                       break;
      default:                                                        break;
   }
}

void CDronePhysics::integrateAccelerating(float dt)
{
   const float a = accelMagnitude(m_config.attackSpeed, m_config.accelPath);
   m_speed += static_cast<float>(a * dt);
   if (m_speed > m_config.attackSpeed)
   {
      m_speed = m_config.attackSpeed;
   }
   const float distThisStep = static_cast<float>(m_speed * dt);
   m_pos.x += static_cast<float>(std::cos(m_dir)) * distThisStep;
   m_pos.y += static_cast<float>(std::sin(m_dir)) * distThisStep;
   m_accumDist += distThisStep;
}

void CDronePhysics::integrateDecelerating(float dt)
{
   const float a = accelMagnitude(m_config.attackSpeed, m_config.accelPath);
   m_speed -= static_cast<float>(a * dt);
   if (m_speed < 0.0f)
   {
      m_speed = 0.0f;
   }
   const float distThisStep = static_cast<float>(m_speed * dt);
   m_pos.x += static_cast<float>(std::cos(m_dir)) * distThisStep;
   m_pos.y += static_cast<float>(std::sin(m_dir)) * distThisStep;
   m_accumDist += distThisStep;
}

void CDronePhysics::integrateMoving(float dt)
{
   const float distThisStep = static_cast<float>(m_speed * dt);
   m_pos.x += static_cast<float>(std::cos(m_dir)) * distThisStep;
   m_pos.y += static_cast<float>(std::sin(m_dir)) * distThisStep;
}

void CDronePhysics::integrateTurning(float dt, float signedAngleSpeed)
{
   const double dAngle = static_cast<double>(signedAngleSpeed) * dt; // signed
   m_accumAngle += static_cast<float>(std::fabs(dAngle));
   m_dir = static_cast<float>(angle::normalizeAngle(m_dir + dAngle));
}

DroneTelemetry CDronePhysics::telemetry() const
{
   DroneTelemetry t;
   t.pos        = m_pos;
   t.speed      = m_speed;
   t.direction  = m_dir;
   t.accumDist  = m_accumDist;
   t.accumAngle = m_accumAngle; 
   t.mode       = m_mode;
   t.simTime    = m_simTime;
   return t;
}

void CDronePhysics::publishTelemetry()
{
   m_simTimePub.store(m_simTime, std::memory_order_relaxed);
   DroneTelemetry snap = telemetry();            // build from live state, off-lock
   std::lock_guard<std::mutex> lock(m_mutex);
   m_published = snap;
}

DroneTelemetry CDronePhysics::getTelemetry() const
{
   std::lock_guard<std::mutex> lock(m_mutex);
   return m_published;
}

bool CDronePhysics::getBoundary(long long k, DroneTelemetry &out) const
{
   std::lock_guard<std::mutex> lock(m_mutex);
   const int slot = static_cast<int>(k % kBoundaryRing);
   if (m_bIdx[slot] != k)
   {
      return false;   // overwritten: the planner lagged > kBoundaryRing steps
   }
   out = m_bSnap[slot];
   return true;
}