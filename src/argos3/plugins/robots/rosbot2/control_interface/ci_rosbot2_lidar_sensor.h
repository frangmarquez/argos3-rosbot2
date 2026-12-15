/**
 * @file <argos3/plugins/robots/rosbot2/control_interface/ci_rosbot2_lidar_sensor.h>
 *
 * The ROSbot 2 LiDAR: a 360-degree scan in the robot's horizontal plane, like a ROS
 * sensor_msgs/LaserScan expressed in the robot frame.
 */

#ifndef CCI_ROSBOT2_LIDAR_SENSOR_H
#define CCI_ROSBOT2_LIDAR_SENSOR_H

namespace argos {
   class CCI_ROSbot2LidarSensor;
}

#include <argos3/core/control_interface/ci_sensor.h>
#include <argos3/core/utility/math/angles.h>

#include <vector>

namespace argos {

   class CCI_ROSbot2LidarSensor : public CCI_Sensor {

   public:

      virtual ~CCI_ROSbot2LidarSensor() {}

      /**
       * One range per beam, in meters. Beam i points at GetAngleMin() + i * GetAngleIncrement(),
       * counter-clockwise; angle 0 is straight ahead. +inf means no echo: nothing within
       * GetRangeMax(), or an object closer than GetRangeMin(), as the real robot's driver reports.
       */
      inline const std::vector<Real>& GetRanges() const {
         return m_vecRanges;
      }

      inline const CRadians& GetAngleMin() const {
         return m_cAngleMin;
      }

      inline const CRadians& GetAngleIncrement() const {
         return m_cAngleIncrement;
      }

      inline Real GetRangeMin() const {
         return m_fRangeMin;
      }

      inline Real GetRangeMax() const {
         return m_fRangeMax;
      }

#ifdef ARGOS_WITH_LUA
      virtual void CreateLuaState(lua_State* pt_lua_state);

      virtual void ReadingsToLuaState(lua_State* pt_lua_state);
#endif

   protected:

      std::vector<Real> m_vecRanges;
      CRadians m_cAngleMin;
      CRadians m_cAngleIncrement;
      Real m_fRangeMin = 0.0;
      Real m_fRangeMax = 0.0;
   };

}

#endif
