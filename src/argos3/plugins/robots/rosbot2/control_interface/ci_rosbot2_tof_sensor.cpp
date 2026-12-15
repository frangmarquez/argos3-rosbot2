/**
 * @file <argos3/plugins/robots/rosbot2/control_interface/ci_rosbot2_tof_sensor.cpp>
 */

#include "ci_rosbot2_tof_sensor.h"

#ifdef ARGOS_WITH_LUA
#include <argos3/core/wrappers/lua/lua_utility.h>
#endif

namespace argos {

   /****************************************/
   /****************************************/

#ifdef ARGOS_WITH_LUA
   void CCI_ROSbot2ToFSensor::CreateLuaState(lua_State* pt_lua_state) {
      CLuaUtility::StartTable(pt_lua_state, "rosbot2_tof");
      for(const SReading& sReading : m_vecReadings) {
         CLuaUtility::AddToTable(pt_lua_state, sReading.Label, sReading.Range);
      }
      CLuaUtility::EndTable(pt_lua_state);
   }
#endif

   /****************************************/
   /****************************************/

#ifdef ARGOS_WITH_LUA
   void CCI_ROSbot2ToFSensor::ReadingsToLuaState(lua_State* pt_lua_state) {
      lua_getfield(pt_lua_state, -1, "rosbot2_tof");
      for(const SReading& sReading : m_vecReadings) {
         CLuaUtility::AddToTable(pt_lua_state, sReading.Label, sReading.Range);
      }
      lua_pop(pt_lua_state, 1);
   }
#endif

   /****************************************/
   /****************************************/

}
