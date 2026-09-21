#ifndef GUIDANCE_H
#define GUIDANCE_H

#include "dto/Coord.h"
#include "dto/DroneConfig.h"
#include "dto/DroneTelemetry.h"
#include "dto/Target.h"
#include <vector>

// Function that calculates the angle between the drone's current
// position and the target coordinates.
bool getAngleToTarget(const Coord &fromPos, const Coord &target,
                      double &outAngleRad);

// Function that checks whether a turn toward the target is necessary
bool checkTurnIsNeeded(float currentDir, double targetAngleRad,
                       float turnThreshold, double &outDiffRad);

// Acceleration magintude                        
inline float accelMagnitude(float attackSpeed, float accelPath)
{
   return (attackSpeed * attackSpeed) / (2.0f * accelPath);
}

bool timeToTurnOut(const DroneConfig &dr, double angle_diff_rad, double &out_time_s);

double timeForDistance(const DroneConfig &dr, double distance);

// Returns the time (s) to travel dist metres from a standing start
// and come to a COMPLETE STOP at the destination.
//
// Two types of behavior are available and depend on distance:
//  dist >= 2*accelPath - TRAPEZOID:
//    [accel 0 -> v over accelPath] + [cruise at v] + [decel v -> 0 over accelPath]
//    time = 2*(v/a) + (dist - 2*accelPath)/v
//  dist <  2*accelPath  - TRIANGLE:
//    The distance is too short to reach maximum speed; drone accelerates to v_peak then immediately
//    decelerates.  By symmetry each half covers dist/2:
//    v_peak = sqrt(a * dist);  time = 2 * sqrt(dist / a)
double timeForDistanceWithStop(const DroneConfig &dr, double distance);

float computeHeadingCorrectionAngle(const DroneConfig &dr,
                                    const DroneTelemetry &telem,
                                    double desiredHeadingRad,
                                    double deadbandOverride);

// Exponentially blends a freshly computed bearing into the previous tick's
// (already smoothed) bearing, to damp tick-to-tick jitter from the
// per-tick drop-point re-convergence before it reaches the turn-abort
// threshold. alpha in (0,1]: 1.0 = no smoothing (use freshBearing as-is).
float smoothBearing(float prevBearing, double freshBearing, float alpha);

// Point BEHIND the target (opposite its direction of travel) at distance
// standoffDist - where the drone delays while validating the target's
// predicted trajectory. Returns false if the target's direction of motion
// isn't established yet (tg.hasMotion == false)
bool buildStandoffPoint(const Target &tg, float standoffDist, Coord &outPoint);

// Calculates the predicted coordinate `outPoint` after `horizon` (s) from
// the most recent sample.
// `dt` - time step between adjacent samples (s).
// `v_coords[0]` - oldest, `v_coords[N-1]` - newest.
bool quadraticRegressionPredict(const std::vector<Coord> &v_coords,
                                double dt,
                                double horizon,
                                Coord &outPoint);
#endif // GUIDANCE_H