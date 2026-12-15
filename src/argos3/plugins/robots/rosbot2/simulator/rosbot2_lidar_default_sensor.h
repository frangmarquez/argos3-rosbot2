/**
 * @file <argos3/plugins/robots/rosbot2/simulator/rosbot2_lidar_default_sensor.h>
 *
 * The simulated ROSbot 2 LiDAR.
 */

#ifndef ROSBOT2_LIDAR_DEFAULT_SENSOR_H
#define ROSBOT2_LIDAR_DEFAULT_SENSOR_H

namespace argos {
   class CControllableEntity;
   class CEmbodiedEntity;
   class CROSbot2LidarDefaultSensor;
}

#include <argos3/core/simulator/sensor.h>
#include <argos3/core/utility/math/rng.h>
#include <argos3/core/utility/math/vector3.h>
#include <argos3/plugins/robots/rosbot2/control_interface/ci_rosbot2_lidar_sensor.h>

namespace argos {

   class CROSbot2LidarDefaultSensor : public CSimulatedSensor,
                                      public CCI_ROSbot2LidarSensor {

   public:

      virtual void SetRobot(CComposableEntity& c_entity);

      virtual void Init(TConfigurationNode& t_tree);

      virtual void Update();

      virtual void Reset();

   private:

      CEmbodiedEntity* m_pcEmbodiedEntity = nullptr;
      CControllableEntity* m_pcControllableEntity = nullptr;
      /** Beam directions in the robot frame */
      std::vector<CVector3> m_vecDirections;
      Real m_fNoiseStdDev = 0.0;
      CRandom::CRNG* m_pcRNG = nullptr;
      bool m_bShowRays = false;
   };

}

#endif
