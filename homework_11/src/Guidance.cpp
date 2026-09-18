#include "common/AngleMath.h"
#include "core/Guidance.h"
#include <cmath>

bool getAngleToTarget(const Coord &fromPos, const Coord &target,
                      double &outAngleRad)
{
   if (fromPos == target) return false;

   const Coord delta = target - fromPos;
   outAngleRad = std::atan2(delta.y, delta.x);
   return true;
}

bool checkTurnIsNeeded(float currentDir, double targetAngleRad,
                       float turnThreshold, double &outDiffRad)
{
   const double cur = angle::normalizeAngle(currentDir);
   const double tgt = angle::normalizeAngle(targetAngleRad);
   outDiffRad = angle::normalizeAngle(tgt - cur);
   return std::fabs(outDiffRad) > turnThreshold;
}

double timeForDistance(float attackSpeed, float accelPath, double distance)
{
   if (attackSpeed <= 0.0f || accelPath <= 0.0f || distance < 0.0)
   {
      return -1.0;
   }
   if (distance == 0.0)
   {
      return  0.0;
   }
   const double v = static_cast<double>(attackSpeed);
   const double s = static_cast<double>(accelPath);
   const float a  = accelMagnitude(attackSpeed, accelPath);
   if (distance <= accelPath)
   {
      // drop point reached before full speed - still in acceleration phase
      return std::sqrt(2.0 * distance / a);
   }
   // Phase 1 - acceleration run
   const double t_acc   = v / a;
   // Phase 2 - cruise at attack speed
   const double t_cruise = (distance - s) / v;
   return t_acc + t_cruise;
}

double timeForDistanceWithStop(float attackSpeed, float accelPath, double distance)
{
   if (attackSpeed <= 0.0f || accelPath <= 0.0f || distance < 0.0)
   {
      return -1.0;
   }
   if (distance == 0.0)
   {
      return  0.0;
   }
   const double v = static_cast<double>(attackSpeed);
   const double s = static_cast<double>(accelPath);
   const float a  = accelMagnitude(attackSpeed, accelPath);
   if (distance >= 2.0 * s)
   {
      // TRAPEZOID: acceleration phase + cruise + deceleration phase
      // (symmetric, same duration on acceleration and deceleration phases)
      const double t_phase  = v / a;
      const double t_cruise = (distance - 2.0 * s) / v;
      return 2.0 * t_phase + t_cruise;
   }
   else
   {
      // TRIANGLE: The distance is too short to reach maximum speed.
      return 2.0 * std::sqrt(distance / a);
   }
}

bool timeToTurnOut(float angularSpeed, double angle_diff_rad, double &out_time_s)
{
   if (!std::isfinite(angle_diff_rad))
   {
      return false;
   }
   if (!(angularSpeed > 0.0))
   {
      return false;
   }
   out_time_s = fabs(angle_diff_rad) / angularSpeed;
   return true;
}