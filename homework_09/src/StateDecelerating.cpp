#include "core/Guidance.h"
#include "core/StateDecelerating.h"
#include "core/StateStopped.h"
#include "dto/DroneContext.h"
#include <cmath>
#include <memory>

std::unique_ptr<IDroneState> CStateDecelerating::execute(DroneContext &ctx)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      return nullptr;
   }
   const float a = accelMagnitude(ctx.config.attackSpeed, ctx.config.accelPath);
   ctx.currentSpeed -=  static_cast<float>(a * ctx.config.simTimeStep);
   if (ctx.currentSpeed < 0.0f)
   {
      ctx.currentSpeed = 0.0f;
   }
   const float distThisStep = static_cast<float>(ctx.currentSpeed * ctx.config.simTimeStep);
   ctx.currentPos.x += static_cast<float>(std::cos(ctx.currentDir)) * distThisStep;
   ctx.currentPos.y += static_cast<float>(std::sin(ctx.currentDir)) * distThisStep;
   ctx.accumDist += distThisStep;
   // Phase ends when the braking distance is covered or speed hits zero
   if (ctx.accumDist >= ctx.config.accelPath || ctx.currentSpeed <= 0.0f)
   {
      ctx.currentSpeed = 0.0f;
      return std::make_unique<CStateStopped>();
   }
   return nullptr;
}