/**
 * @file <argos3/plugins/robots/rosbot2/control_interface/ci_rosbot2_tof_sensor.h>
 *
 * The ROSbot 2 time-of-flight range sensors (VL53L0X): two at the front corners and two at
 * the rear corners, like the ROS sensor_msgs/Range topics of the real robot.
 */

#ifndef CCI_ROSBOT2_TOF_SENSOR_H
#define CCI_ROSBOT2_TOF_SENSOR_H

namespace argos {
   class CCI_ROSbot2ToFSensor;
}

#include <argos3/core/control_interface/ci_sensor.h>

#include <string>
#include <vector>

namespace argos {

   class CCI_ROSbot2ToFSensor : public CCI_Sensor {

   public:

      struct SReading {
         /** "fl", "fr", "rl" or "rr": front/rear, left/right */
         std::string Label;
         /** In meters; NaN when nothing is within GetRangeMin()..GetRangeMax(), as the firmware sends */
         Real Range;
      };

   public:

      virtual ~CCI_ROSbot2ToFSensor() {}

      inline const std::vector<SReading>& GetReadings() const {
         return m_vecReadings;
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

      std::vector<SReading> m_vecReadings;
      Real m_fRangeMin = 0.0;
      Real m_fRangeMax = 0.0;
   };

}

#endif
