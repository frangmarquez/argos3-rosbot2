/**
 * @file <argos3/plugins/robots/rosbot2/simulator/rosbot2_ray_casting.h>
 *
 * The range along one beam, shared by the LiDAR and the time-of-flight sensors.
 */

#ifndef ROSBOT2_RAY_CASTING_H
#define ROSBOT2_RAY_CASTING_H

#include <argos3/core/simulator/entity/controllable_entity.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/core/simulator/physics_engine/physics_engine.h>
#include <argos3/core/utility/math/ray3.h>

#include <limits>

namespace argos {

   /**
    * Distance in meters from c_start along c_direction (robot frame; c_direction is a unit
    * vector) to the closest body other than the robot's own, or +inf if nothing is within
    * f_range_max. With pc_show_rays set, the beam is recorded so that the visualization can
    * draw it.
    */
   inline Real ROSbot2Range(CEmbodiedEntity& c_robot,
                            const CVector3& c_start,
                            const CVector3& c_direction,
                            Real f_range_max,
                            CControllableEntity* pc_show_rays) {
      const SAnchor& sOrigin = c_robot.GetOriginAnchor();
      CVector3 cStart(c_start);
      cStart.Rotate(sOrigin.Orientation);
      cStart += sOrigin.Position;
      CVector3 cEnd(c_direction * f_range_max);
      cEnd.Rotate(sOrigin.Orientation);
      cEnd += cStart;
      CRay3 cRay(cStart, cEnd);
      SEmbodiedEntityIntersectionItem sHit;
      if(GetClosestEmbodiedEntityIntersectedByRay(sHit, cRay, c_robot)) {
         if(pc_show_rays != nullptr) {
            pc_show_rays->AddIntersectionPoint(cRay, sHit.TOnRay);
            pc_show_rays->AddCheckedRay(true, cRay);
         }
         return cRay.GetDistance(sHit.TOnRay);
      }
      if(pc_show_rays != nullptr) {
         pc_show_rays->AddCheckedRay(false, cRay);
      }
      return std::numeric_limits<Real>::infinity();
   }

}

#endif
