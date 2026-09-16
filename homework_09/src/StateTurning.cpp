#include "common/AngleMath.h"
#include "core/StateTurning.h"
#include "core/StateAccelerating.h"
#include "core/StateAccelerating.h"
#include "core/StateTurning.h"
#include "dto/DroneContext.h"
#include "interfaces/IDroneState.h"
#include <cmath>
#include <memory>

std::unique_ptr<IDroneState> CStateTurning::execute(DroneContext &ctx)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      return nullptr;
   }
   double dAngle = ctx.config.angularSpeed * ctx.config.simTimeStep;
   ctx.accumAngle += static_cast<float>(dAngle);
   const float sign = (ctx.requiredAngle >= 0.0f) ? 1.0f : -1.0f;
   ctx.currentDir =  static_cast<float>(angle::normalizeAngle(ctx.currentDir + sign * dAngle));
   if (ctx.accumAngle >= std::fabs(ctx.requiredAngle))
   {
      // Turn complete - begin acceleration to the selected direction
      ctx.currentDir = ctx.targetBearing;
      ctx.accumDist = 0.0f;
      ctx.accumAngle = 0.0f;
      ctx.currentSpeed = 0.0f;
      return std::make_unique<CStateAccelerating>();
   }
   return nullptr;
}