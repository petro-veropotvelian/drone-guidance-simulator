#include "common/AngleMath.h"
#include "core/Guidance.h"
#include <algorithm>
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

double timeForDistance(const DroneConfig &dr, double distance)
{
   if (dr.attackSpeed <= 0.0f || dr.accelPath <= 0.0f || distance < 0.0)
   {
      return -1.0;
   }
   if (distance == 0.0)
   {
      return  0.0;
   }
   const double v = static_cast<double>(dr.attackSpeed);
   const double s = static_cast<double>(dr.accelPath);
   const float a  = accelMagnitude(dr.attackSpeed, dr.accelPath);
   if (distance <= dr.accelPath)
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

double timeForDistanceWithStop(const DroneConfig &dr, double distance)
{
   if (dr.attackSpeed <= 0.0f || dr.accelPath <= 0.0f || distance < 0.0)
   {
      return -1.0;
   }
   if (distance == 0.0)
   {
      return  0.0;
   }
   const double v = static_cast<double>(dr.attackSpeed);
   const double s = static_cast<double>(dr.accelPath);
   const float a  = accelMagnitude(dr.attackSpeed, dr.accelPath);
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

bool timeToTurnOut(const DroneConfig &dr, double angle_diff_rad, double &out_time_s)
{
   if (!std::isfinite(angle_diff_rad))
   {
      return false;
   }
   if (!(dr.angularSpeed > 0.0))
   {
      return false;
   }
   out_time_s = fabs(angle_diff_rad) / dr.angularSpeed;
   return true;
}

float computeHeadingCorrectionAngle(const DroneConfig &dr,
                                    const DroneTelemetry &telem,
                                    double desiredHeadingRad,
                                    double deadbandOverride)
{
   const double deadband = (deadbandOverride >= 0.0) ? deadbandOverride : dr.turnThreshold;
   const double remaining = angle::normalizeAngle(desiredHeadingRad - telem.direction);
   if (std::fabs(remaining) <= deadband)
   {
      return 0.0f;
   }
   if (dr.simTimeStep <= 0.0f || dr.angularSpeed <= 0.0f)
   {
      return 0.0f;
   }
   const double wMax = dr.angularSpeed;
   const double rateCmd = remaining /dr.simTimeStep;
   const double angleSpeed = std::clamp(rateCmd, -wMax, wMax);
   return static_cast<float>(angleSpeed);
}

float smoothBearing(float prevBearing, double freshBearing, float alpha)
{
   const double diff = angle::normalizeAngle(freshBearing - static_cast<double>(prevBearing));
   return static_cast<float>(angle::normalizeAngle(static_cast<double>(prevBearing) + diff * alpha));
}

bool buildStandoffPoint(const Target &tg, float standoffDist, Coord &outPoint)
{
   if (!tg.hasMotion)
   {
      return false;
   }
   const float cosD = std::cos(tg.direction);
   const float sinD = std::sin(tg.direction);
   outPoint.x = tg.currCoord.x - standoffDist * cosD;
   outPoint.y = tg.currCoord.y - standoffDist * sinD;
   return true;
}

bool quadraticRegressionPredict(const std::vector<Coord> &v_coords,
                                double dt,
                                double horizon,
                                Coord &outPoint)
{
   const size_t N = v_coords.size();
   if (N < 3)
   {
      return false;
   }
   if (dt <= 0.0)
   {
      return false;
   }
   // general case: N >= 3
   const double c = (static_cast<double>(N) - 1.0) / 2.0;
   // calculate S2 and S4 (depend only on N and c)
   double S2 = 0.0;
   double S4 = 0.0;
   for (size_t k = 0; k < N; ++k)
   {
      double tau = static_cast<double>(k) - c;
      double t2 = tau * tau;
      S2 += t2;
      S4 += t2 * t2;
   }
   const double D = static_cast<double>(N) * S4 - S2 * S2;
   // if D is close to zero — a degenerate case
   // (very small N or symmetry); handle it as linear.
   const double eps = 1e-12;
   if (std::abs(D) < eps)
   {
      // fallback: centered linear regression
      double sum_x = 0.0, sum_y = 0.0;
      double sum_tau_x = 0.0, sum_tau_y = 0.0;
      for (size_t k = 0; k < N; ++k)
      {
         double tau = static_cast<double>(k) - c;
         sum_x += v_coords[k].x;
         sum_y += v_coords[k].y;
         sum_tau_x += tau * v_coords[k].x;
         sum_tau_y += tau * v_coords[k].y;
      }
      double a1x = sum_tau_x / S2;
      double a1y = sum_tau_y / S2;
      double a0x = sum_x / static_cast<double>(N);
      double a0y = sum_y / static_cast<double>(N);

      double tau_future = c + horizon / dt;
      outPoint.x = static_cast<float>(a0x + a1x * tau_future);
      outPoint.y = static_cast<float>(a0y + a1y * tau_future);
      return true;
   }
   // collect the summs for x and y
   double sum_x = 0.0, sum_y = 0.0;
   double sum_tau_x = 0.0, sum_tau_y = 0.0;
   double sum_tau2_x = 0.0, sum_tau2_y = 0.0;

   for (size_t k = 0; k < N; ++k)
   {
      double tau = static_cast<double>(k) - c;
      double t2 = tau * tau;
      const double xk = v_coords[k].x;
      const double yk = v_coords[k].y;

      sum_x += xk;
      sum_y += yk;
      sum_tau_x += tau * xk;
      sum_tau_y += tau * yk;
      sum_tau2_x += t2 * xk;
      sum_tau2_y += t2 * yk;
   }
   // coefficients for x
   double a1x = sum_tau_x / S2;
   double a0x = (S4 * sum_x - S2 * sum_tau2_x) / D;
   double a2x = (static_cast<double>(N) * sum_tau2_x - S2 * sum_x) / D;
   // coefficients for y
   double a1y = sum_tau_y / S2;
   double a0y = (S4 * sum_y - S2 * sum_tau2_y) / D;
   double a2y = (static_cast<double>(N) * sum_tau2_y - S2 * sum_y) / D;
   // prediction: tau_future relative to the center; the most recent sample has tau = c
   double tau_future = c + horizon / dt;

   outPoint.x = static_cast<float>(a0x + a1x * tau_future + a2x * tau_future * tau_future);
   outPoint.y = static_cast<float>(a0y + a1y * tau_future + a2y * tau_future * tau_future);
   return true;
} // end of quadraticRegerssionPredict