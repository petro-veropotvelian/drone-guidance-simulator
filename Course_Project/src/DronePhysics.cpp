#include "core/DronePhysics.h"
#include "common/AngleMath.h"
#include "core/Guidance.h" // accelMagnitude
#include "dto/DroneCommand.h"
#include "dto/DroneConfig.h"
#include <algorithm>
#include <cmath>

void CDronePhysics::enterMode(DroneState newMode, float speedSetpoint)
{
   switch (newMode)
   {
      case Drone::ACCELERATING:
         m_accumDist  = 0.0f;
         m_accumAngle = 0.0f;
         break;
      case Drone::MOVING:
         m_accumDist  = 0.0f;
         if (speedSetpoint < 0.0f)
         {
            m_speed = m_config.attackSpeed;
         }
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
   // N physics sub-steps per planner tick: simTimeStep / physicsTimeStep (=10).
   m_substepsPerTick = 1;
   if (m_config.physicsTimeStep > 0.0f && m_config.simTimeStep > 0.0f)
   {
      m_substepsPerTick = std::max(1,
         static_cast<int>(std::lround(static_cast<double>(m_config.simTimeStep) /
                                      m_config.physicsTimeStep)));
   }
}

void CDronePhysics::step(const DroneCommand &cmd)
{
   if (m_mode != cmd.state)
   {
      enterMode(cmd.state, cmd.speedSetpoint);
   }

   const float dt = (m_config.physicsTimeStep > 0.0f) ? m_config.physicsTimeStep
                                                       : m_config.simTimeStep;
   m_simTime += dt;   // one integrated substep of sim-time

   switch (m_mode)
   {
      case Drone::ACCELERATING: integrateAccelerating(dt, cmd.speedSetpoint, cmd.angleSpeed);   break;
      case Drone::DECELERATING: integrateDecelerating(dt, cmd.speedSetpoint, cmd.angleSpeed);   break;
      case Drone::MOVING:       integrateMoving(dt, cmd.angleSpeed);                            break;
      case Drone::TURNING:      integrateTurning(dt, cmd.angleSpeed); break;
      case Drone::STOPPED:      /* no motion */                       break;
      default:                                                        break;
   }
}

void CDronePhysics::integrateAccelerating(float dt, float speedSetpoint, float signedAngleSpeed)
{
   const float capped = std::clamp(signedAngleSpeed, -m_config.angularSpeed, m_config.angularSpeed);
   const double dAngle = static_cast<double>(capped) * dt;
   m_dir = static_cast<float>(angle::normalizeAngle(m_dir + dAngle));

   const float cap = (speedSetpoint >= 0.0f) ? speedSetpoint : m_config.attackSpeed;
   const float a = accelMagnitude(m_config.attackSpeed, m_config.accelPath);
   m_speed += static_cast<float>(a * dt);
   if (m_speed > cap)
   {
      m_speed = cap;
   }
   if (m_speed > m_config.attackSpeed)
   {
      m_speed = m_config.attackSpeed;
   }
   const float distThisStep = static_cast<float>(m_speed * dt);
   m_pos.x += static_cast<float>(std::cos(m_dir)) * distThisStep;
   m_pos.y += static_cast<float>(std::sin(m_dir)) * distThisStep;
   m_accumDist += distThisStep;
}

void CDronePhysics::integrateDecelerating(float dt, float speedSetpoint, float signedAngleSpeed)
{
   const float capped = std::clamp(signedAngleSpeed, -m_config.angularSpeed, m_config.angularSpeed);
   const double dAngle = static_cast<double>(capped) * dt;
   m_dir = static_cast<float>(angle::normalizeAngle(m_dir + dAngle));

   const float floorSpeed = (speedSetpoint >= 0.0f) ? speedSetpoint : 0.0f;
   const float a = accelMagnitude(m_config.attackSpeed, m_config.accelPath);
   m_speed -= static_cast<float>(a * dt);
   if (m_speed < floorSpeed)
   {
      m_speed = floorSpeed;
   }
   if (m_speed < 0.0f)
   {
      m_speed = 0.0f;
   }
   const float distThisStep = static_cast<float>(m_speed * dt);
   m_pos.x += static_cast<float>(std::cos(m_dir)) * distThisStep;
   m_pos.y += static_cast<float>(std::sin(m_dir)) * distThisStep;
   m_accumDist += distThisStep;
}

void CDronePhysics::integrateMoving(float dt, float signedAngleSpeed)
{
   const float capped = std::clamp(signedAngleSpeed,
                                   -m_config.angularSpeed, m_config.angularSpeed);
   const double dAngle = static_cast<double>(capped) * dt;
   m_dir = static_cast<float>(angle::normalizeAngle(m_dir + dAngle));
   const float distThisStep = static_cast<float>(m_speed * dt);
   m_pos.x += static_cast<float>(std::cos(m_dir)) * distThisStep;
   m_pos.y += static_cast<float>(std::sin(m_dir)) * distThisStep;
}

void CDronePhysics::integrateTurning(float dt, float signedAngleSpeed)
{
   const float capped = std::clamp(signedAngleSpeed,
                                   -m_config.angularSpeed, m_config.angularSpeed);
   const double dAngle = static_cast<double>(capped) * dt; // signed
   m_accumAngle += static_cast<float>(std::fabs(dAngle));
   m_dir = static_cast<float>(angle::normalizeAngle(m_dir + dAngle));
}

DroneTelemetry CDronePhysics::advanceOneTick(const DroneCommand &cmd)
{
   for (int i = 0; i < m_substepsPerTick; ++i)
   {
      step(cmd);
   }
   return telemetry();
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