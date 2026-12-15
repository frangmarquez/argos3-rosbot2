/**
 * @file <argos3/plugins/robots/rosbot2/simulator/rosbot2_lidar_default_sensor.cpp>
 */

#include "rosbot2_lidar_default_sensor.h"
#include "rosbot2_measures.h"
#include "rosbot2_ray_casting.h"

#include <argos3/core/simulator/entity/composable_entity.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace argos {

   /****************************************/
   /****************************************/

   void CROSbot2LidarDefaultSensor::SetRobot(CComposableEntity& c_entity) {
      try {
         m_pcEmbodiedEntity = &(c_entity.GetComponent<CEmbodiedEntity>("body"));
         m_pcControllableEntity = &(c_entity.GetComponent<CControllableEntity>("controller"));
      }
      catch(CARGoSException& ex) {
         THROW_ARGOSEXCEPTION_NESTED("Can't set robot for the ROSbot 2 LiDAR sensor", ex);
      }
   }

   /****************************************/
   /****************************************/

   void CROSbot2LidarDefaultSensor::Init(TConfigurationNode& t_tree) {
      try {
         CCI_ROSbot2LidarSensor::Init(t_tree);
         UInt32 unSamples = ROSBOT2_LIDAR_SAMPLES;
         m_fRangeMin = ROSBOT2_LIDAR_RANGE_MIN;
         m_fRangeMax = ROSBOT2_LIDAR_RANGE_MAX;
         GetNodeAttributeOrDefault(t_tree, "samples", unSamples, unSamples);
         GetNodeAttributeOrDefault(t_tree, "range_min", m_fRangeMin, m_fRangeMin);
         GetNodeAttributeOrDefault(t_tree, "range_max", m_fRangeMax, m_fRangeMax);
         GetNodeAttributeOrDefault(t_tree, "noise_std_dev", m_fNoiseStdDev, m_fNoiseStdDev);
         GetNodeAttributeOrDefault(t_tree, "show_rays", m_bShowRays, m_bShowRays);
         if(unSamples == 0) {
            THROW_ARGOSEXCEPTION("'samples' must be positive");
         }
         if(m_fRangeMin < 0.0 || m_fRangeMax <= m_fRangeMin) {
            THROW_ARGOSEXCEPTION("Need 0 <= 'range_min' < 'range_max'");
         }
         if(m_fNoiseStdDev < 0.0) {
            THROW_ARGOSEXCEPTION("'noise_std_dev' cannot be negative");
         }
         if(m_fNoiseStdDev > 0.0) {
            m_pcRNG = CRandom::CreateRNG("argos");
         }
         m_cAngleMin = -CRadians::PI;
         m_cAngleIncrement = CRadians::TWO_PI / unSamples;
         m_vecDirections.resize(unSamples);
         for(UInt32 i = 0; i < unSamples; ++i) {
            CRadians cAngle = m_cAngleMin + m_cAngleIncrement * static_cast<Real>(i);
            m_vecDirections[i].Set(Cos(cAngle), Sin(cAngle), 0.0);
         }
         m_vecRanges.assign(unSamples, std::numeric_limits<Real>::infinity());
      }
      catch(CARGoSException& ex) {
         THROW_ARGOSEXCEPTION_NESTED("Initialization error in the ROSbot 2 LiDAR sensor", ex);
      }
   }

   /****************************************/
   /****************************************/

   void CROSbot2LidarDefaultSensor::Update() {
      const CVector3 cStart(ROSBOT2_LIDAR_X, 0.0, ROSBOT2_LIDAR_Z);
      CControllableEntity* pcShowRays = m_bShowRays ? m_pcControllableEntity : nullptr;
      for(size_t i = 0; i < m_vecDirections.size(); ++i) {
         m_vecRanges[i] = ROSbot2Range(*m_pcEmbodiedEntity, cStart, m_vecDirections[i],
                                       m_fRangeMax, pcShowRays);
         if(m_vecRanges[i] < m_fRangeMin) {
            /* No echo this close: the driver publishes it as nothing in range [DRV] */
            m_vecRanges[i] = std::numeric_limits<Real>::infinity();
         }
         else if(m_pcRNG != nullptr && std::isfinite(m_vecRanges[i])) {
            m_vecRanges[i] += m_pcRNG->Gaussian(m_fNoiseStdDev);
         }
      }
   }

   /****************************************/
   /****************************************/

   void CROSbot2LidarDefaultSensor::Reset() {
      std::fill(m_vecRanges.begin(), m_vecRanges.end(), std::numeric_limits<Real>::infinity());
   }

   /****************************************/
   /****************************************/

   REGISTER_SENSOR(CROSbot2LidarDefaultSensor,
                   "rosbot2_lidar", "default",
                   "argos3-rosbot2 contributors",
                   "1.0",
                   "The ROSbot 2 LiDAR.",
                   "A 360-degree scan in the robot's horizontal plane, from the LiDAR on top of the\n"
                   "ROSbot 2. In controllers, include ci_rosbot2_lidar_sensor.h. Beam i points at\n"
                   "angle_min + i * angle_increment, counter-clockwise, with angle_min = -pi and\n"
                   "angle 0 straight ahead. Ranges are in meters; +inf means no echo: nothing\n"
                   "within range_max, or an object closer than range_min, as the real robot's\n"
                   "sllidar_ros2 driver publishes it. The scan plane is 0.134 m above the ground:\n"
                   "lower objects are not seen.\n\n"
                   "REQUIRED XML CONFIGURATION\n\n"
                   "  <controllers>\n"
                   "    ...\n"
                   "    <my_controller ...>\n"
                   "      ...\n"
                   "      <sensors>\n"
                   "        ...\n"
                   "        <rosbot2_lidar implementation=\"default\" />\n"
                   "        ...\n"
                   "      </sensors>\n"
                   "      ...\n"
                   "    </my_controller>\n"
                   "    ...\n"
                   "  </controllers>\n\n"
                   "OPTIONAL XML CONFIGURATION\n\n"
                   "The defaults are those of the RPLIDAR A2M12 of the ROSbot 2R. For the RPLIDAR A3\n"
                   "of the ROSbot 2 PRO, set range_max=\"25\".\n"
                   " - 'samples': beams per scan (default 1600). Fewer beams run faster.\n"
                   " - 'range_min', 'range_max': in meters (defaults 0.2 and 12).\n"
                   " - 'noise_std_dev': standard deviation of a Gaussian noise added to every finite\n"
                   "   range, in meters (default 0; Husarion's Gazebo model uses 0.05).\n"
                   " - 'show_rays': draw the beams in the Qt-OpenGL visualization (default false).\n",
                   "Usable"
      );

   /****************************************/
   /****************************************/

}
