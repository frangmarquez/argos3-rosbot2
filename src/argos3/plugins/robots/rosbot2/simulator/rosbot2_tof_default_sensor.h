/**
 * @file <argos3/plugins/robots/rosbot2/simulator/rosbot2_tof_default_sensor.h>
 *
 * The simulated ROSbot 2 time-of-flight range sensors.
 */

#ifndef ROSBOT2_TOF_DEFAULT_SENSOR_H
#define ROSBOT2_TOF_DEFAULT_SENSOR_H

namespace argos {
   class CControllableEntity;
   class CEmbodiedEntity;
   class CROSbot2ToFDefaultSensor;
}

#include <argos3/core/simulator/sensor.h>
#include <argos3/core/utility/math/rng.h>
#include <argos3/core/utility/math/vector3.h>
#include <argos3/plugins/robots/rosbot2/control_interface/ci_rosbot2_tof_sensor.h>

namespace argos {

   class CROSbot2ToFDefaultSensor : public CSimulatedSensor,
                                    public CCI_ROSbot2ToFSensor {

   public:

      virtual void SetRobot(CComposableEntity& c_entity);

      virtual void Init(TConfigurationNode& t_tree);

      virtual void Update();

      virtual void Reset();

   private:

      CEmbodiedEntity* m_pcEmbodiedEntity = nullptr;
      CControllableEntity* m_pcControllableEntity = nullptr;
      /** Per sensor, in the robot frame: where its beams start, and their directions */
      std::vector<CVector3> m_vecStarts;
      std::vector<std::vector<CVector3>> m_vecBeams;
      /** Ticks between two refreshes, and left until the next */
      UInt32 m_unPeriodTicks = 1;
      UInt32 m_unTicksToUpdate = 0;
      Real m_fNoiseStdDev = 0.0;
      CRandom::CRNG* m_pcRNG = nullptr;
      bool m_bShowRays = false;
   };

}

#endif
