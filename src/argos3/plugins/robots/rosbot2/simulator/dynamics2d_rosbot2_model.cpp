/**
 * @file <argos3/plugins/robots/rosbot2/simulator/dynamics2d_rosbot2_model.cpp>
 */

#include "dynamics2d_rosbot2_model.h"
#include "rosbot2_measures.h"

#include <argos3/plugins/simulator/physics_engines/dynamics2d/dynamics2d_engine.h>

#include <algorithm>

namespace argos {

   /****************************************/
   /****************************************/

   enum ROSBOT2_WHEELS {
      ROSBOT2_LEFT_WHEEL = 0,
      ROSBOT2_RIGHT_WHEEL = 1
   };

   /****************************************/
   /****************************************/

   CDynamics2DROSbot2Model::CDynamics2DROSbot2Model(CDynamics2DEngine& c_engine,
                                                    CROSbot2Entity& c_entity) :
      CDynamics2DSingleBodyObjectModel(c_engine, c_entity),
      m_cWheeledEntity(c_entity.GetWheeledEntity()),
      m_cDiffSteering(c_engine,
                      ROSBOT2_MAX_FORCE,
                      ROSBOT2_MAX_TORQUE,
                      ROSBOT2_EFFECTIVE_WHEEL_SEPARATION,
                      c_entity.GetConfigurationNode()),
      m_pfCurrentWheelVelocity(m_cWheeledEntity.GetWheelVelocities()) {
      /* The body, at the entity's position and orientation */
      cpBody* ptBody =
         cpSpaceAddBody(GetDynamics2DEngine().GetPhysicsSpace(),
                        cpBodyNew(ROSBOT2_MASS,
                                  cpMomentForBox(ROSBOT2_MASS,
                                                 ROSBOT2_LENGTH,
                                                 ROSBOT2_WIDTH)));
      const CVector3& cPosition = GetEmbodiedEntity().GetOriginAnchor().Position;
      ptBody->p = cpv(cPosition.GetX(), cPosition.GetY());
      CRadians cXAngle, cYAngle, cZAngle;
      GetEmbodiedEntity().GetOriginAnchor().Orientation.ToEulerAngles(cZAngle, cYAngle, cXAngle);
      cpBodySetAngle(ptBody, cZAngle.GetValue());
      /* A box footprint: chassis length times the outer width of the wheels */
      cpShape* ptShape =
         cpSpaceAddShape(GetDynamics2DEngine().GetPhysicsSpace(),
                         cpBoxShapeNew(ptBody,
                                       ROSBOT2_LENGTH,
                                       ROSBOT2_WIDTH));
      ptShape->e = 0.0; // No elasticity
      ptShape->u = 0.7; // Rubber wheels and aluminium body: lots of friction
      /* The body follows the differential steering control */
      m_cDiffSteering.AttachTo(ptBody);
      SetBody(ptBody, ROSBOT2_HEIGHT);
   }

   /****************************************/
   /****************************************/

   CDynamics2DROSbot2Model::~CDynamics2DROSbot2Model() {
      m_cDiffSteering.Detach();
   }

   /****************************************/
   /****************************************/

   void CDynamics2DROSbot2Model::Reset() {
      CDynamics2DSingleBodyObjectModel::Reset();
      m_cDiffSteering.Reset();
      m_fTargetLinear = m_fTargetAngular = m_fLinear = m_fAngular = 0.0;
   }

   /****************************************/
   /****************************************/

   void CDynamics2DROSbot2Model::UpdateFromEntityStatus() {
      /* The wheel commands as the twist Husarion's controller receives, within its speed limits */
      const Real fLeft = m_pfCurrentWheelVelocity[ROSBOT2_LEFT_WHEEL];
      const Real fRight = m_pfCurrentWheelVelocity[ROSBOT2_RIGHT_WHEEL];
      m_fTargetLinear = std::clamp((fLeft + fRight) * 0.5,
                                   -ROSBOT2_MAX_LINEAR_SPEED, ROSBOT2_MAX_LINEAR_SPEED);
      m_fTargetAngular = std::clamp((fRight - fLeft) / ROSBOT2_EFFECTIVE_WHEEL_SEPARATION,
                                    -ROSBOT2_MAX_ANGULAR_SPEED, ROSBOT2_MAX_ANGULAR_SPEED);
      m_pfWheelSum[ROSBOT2_LEFT_WHEEL] = m_pfWheelSum[ROSBOT2_RIGHT_WHEEL] = 0.0;
      m_unSubSteps = 0;
   }

   /****************************************/
   /****************************************/

   void CDynamics2DROSbot2Model::UpdatePhysics() {
      /* The controller's acceleration limits, at each sub-step (100 Hz, as the controller, at the
         default 10 ticks per second and 10 iterations) */
      const Real fStep = GetDynamics2DEngine().GetPhysicsClockTick();
      m_fLinear += std::clamp(m_fTargetLinear - m_fLinear,
                              -ROSBOT2_MAX_LINEAR_ACCELERATION * fStep,
                              ROSBOT2_MAX_LINEAR_ACCELERATION * fStep);
      m_fAngular += std::clamp(m_fTargetAngular - m_fAngular,
                               -ROSBOT2_MAX_ANGULAR_ACCELERATION * fStep,
                               ROSBOT2_MAX_ANGULAR_ACCELERATION * fStep);
      /* The motors cannot exceed the robot's top speed */
      const Real fHalfTurn = m_fAngular * ROSBOT2_EFFECTIVE_WHEEL_SEPARATION * 0.5;
      const Real fLeft = std::clamp(m_fLinear - fHalfTurn, -ROSBOT2_MAX_WHEEL_SPEED, ROSBOT2_MAX_WHEEL_SPEED);
      const Real fRight = std::clamp(m_fLinear + fHalfTurn, -ROSBOT2_MAX_WHEEL_SPEED, ROSBOT2_MAX_WHEEL_SPEED);
      m_cDiffSteering.SetWheelVelocity(fLeft, fRight);
      m_pfWheelSum[ROSBOT2_LEFT_WHEEL] += fLeft;
      m_pfWheelSum[ROSBOT2_RIGHT_WHEEL] += fRight;
      ++m_unSubSteps;
   }

   /****************************************/
   /****************************************/

   void CDynamics2DROSbot2Model::UpdateEntityStatus() {
      CDynamics2DSingleBodyObjectModel::UpdateEntityStatus();
      /* The differential_steering sensor reads these after the step: speed times the tick is
         then the distance each wheel covered */
      if(m_unSubSteps > 0) {
         Real pfAverage[2] = {
            m_pfWheelSum[ROSBOT2_LEFT_WHEEL] / m_unSubSteps,
            m_pfWheelSum[ROSBOT2_RIGHT_WHEEL] / m_unSubSteps
         };
         m_cWheeledEntity.SetVelocities(pfAverage);
      }
   }

   /****************************************/
   /****************************************/

   REGISTER_STANDARD_DYNAMICS2D_OPERATIONS_ON_ENTITY(CROSbot2Entity, CDynamics2DROSbot2Model);

   /****************************************/
   /****************************************/

}
