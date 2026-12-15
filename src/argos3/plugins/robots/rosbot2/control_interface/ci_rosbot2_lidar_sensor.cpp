/**
 * @file <argos3/plugins/robots/rosbot2/control_interface/ci_rosbot2_lidar_sensor.cpp>
 */

#include "ci_rosbot2_lidar_sensor.h"

#ifdef ARGOS_WITH_LUA
#include <argos3/core/wrappers/lua/lua_utility.h>
#endif

namespace argos {

   /****************************************/
   /****************************************/

#ifdef ARGOS_WITH_LUA
   void CCI_ROSbot2LidarSensor::CreateLuaState(lua_State* pt_lua_state) {
      CLuaUtility::StartTable(pt_lua_state, "rosbot2_lidar");
      CLuaUtility::AddToTable(pt_lua_state, "angle_min",       m_cAngleMin.GetValue());
      CLuaUtility::AddToTable(pt_lua_state, "angle_increment", m_cAngleIncrement.GetValue());
      CLuaUtility::AddToTable(pt_lua_state, "range_min",       m_fRangeMin);
      CLuaUtility::AddToTable(pt_lua_state, "range_max",       m_fRangeMax);
      CLuaUtility::StartTable(pt_lua_state, "ranges");
      for(size_t i = 0; i < m_vecRanges.size(); ++i) {
         CLuaUtility::AddToTable(pt_lua_state, static_cast<int>(i + 1), m_vecRanges[i]);
      }
      CLuaUtility::EndTable(pt_lua_state);
      CLuaUtility::EndTable(pt_lua_state);
   }
#endif

   /****************************************/
   /****************************************/

#ifdef ARGOS_WITH_LUA
   void CCI_ROSbot2LidarSensor::ReadingsToLuaState(lua_State* pt_lua_state) {
      lua_getfield(pt_lua_state, -1, "rosbot2_lidar");
      lua_getfield(pt_lua_state, -1, "ranges");
      for(size_t i = 0; i < m_vecRanges.size(); ++i) {
         lua_pushnumber(pt_lua_state, m_vecRanges[i]);
         lua_rawseti(pt_lua_state, -2, static_cast<lua_Integer>(i + 1));
      }
      lua_pop(pt_lua_state, 2);
   }
#endif

   /****************************************/
   /****************************************/

}
