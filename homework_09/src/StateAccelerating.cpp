#include "core/Guidance.h"
#include "core/StateAccelerating.h"
#include "core/StateMoving.h"
#include "dto/DroneContext.h"
#include "interfaces/IDroneState.h"
#include <cmath>
#include <memory>


std::unique_ptr<IDroneState> CStateAccelerating::execute(DroneContext &ctx)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      return nullptr;
   }
   // Caclulate acceleration magnitude
   const float a = accelMagnitude(ctx.config.attackSpeed, ctx.config.accelPath);
   // update speed
   ctx.currentSpeed += static_cast<float>(a * ctx.config.simTimeStep);
   if (ctx.currentSpeed > ctx.config.attackSpeed)
   {
      ctx.currentSpeed = ctx.config.attackSpeed;
   }
   // Advance position along current direction
   const float distThisStep = static_cast<float>(ctx.currentSpeed *  ctx.config.simTimeStep);
   ctx.currentPos.x += static_cast<float>(std::cos(ctx.currentDir)) * distThisStep;
   ctx.currentPos.y += static_cast<float>(std::sin(ctx.currentDir)) * distThisStep;
   ctx.accumDist += distThisStep;
   if (ctx.accumDist >= ctx.config.accelPath)
   {
      ctx.currentSpeed = ctx.config.attackSpeed;
      ctx.accumDist = 0.0f;
      return std::make_unique<CStateMoving>();
   }
   return nullptr;
}