/**
 * @file <argos3/plugins/robots/rosbot2/simulator/dynamics2d_rosbot2_model.h>
 *
 * The ROSbot 2 in the dynamics2d physics engine.
 */

#ifndef DYNAMICS2D_ROSBOT2_MODEL_H
#define DYNAMICS2D_ROSBOT2_MODEL_H

namespace argos {
   class CDynamics2DROSbot2Model;
}

#include <argos3/plugins/simulator/physics_engines/dynamics2d/dynamics2d_single_body_object_model.h>
#include <argos3/plugins/simulator/physics_engines/dynamics2d/dynamics2d_differentialsteering_control.h>
#include <argos3/plugins/robots/rosbot2/simulator/rosbot2_entity.h>

namespace argos {

   class CDynamics2DROSbot2Model : public CDynamics2DSingleBodyObjectModel {

   public:

      CDynamics2DROSbot2Model(CDynamics2DEngine& c_engine,
                              CROSbot2Entity& c_entity);

      virtual ~CDynamics2DROSbot2Model();

      virtual void Reset();

      /** Reads the commanded wheel speeds, once per tick */
      virtual void UpdateFromEntityStatus();

      /** Moves the speeds towards the command, at every physics sub-step */
      virtual void UpdatePhysics();

      /** Reports the wheel speeds the robot had, on average over the tick */
      virtual void UpdateEntityStatus();

   private:

      CWheeledEntity& m_cWheeledEntity;
      CDynamics2DDifferentialSteeringControl m_cDiffSteering;
      const Real* m_pfCurrentWheelVelocity;
      /** The commanded twist within the speed limits, and the robot's (m/s and rad/s) */
      Real m_fTargetLinear = 0.0, m_fTargetAngular = 0.0;
      Real m_fLinear = 0.0, m_fAngular = 0.0;
      /** Wheel speeds summed over this tick's sub-steps, and how many */
      Real m_pfWheelSum[2] = {0.0, 0.0};
      UInt32 m_unSubSteps = 0;
   };

}

#endif
