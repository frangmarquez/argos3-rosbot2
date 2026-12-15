/**
 * @file <argos3/plugins/robots/rosbot2/simulator/rosbot2_entity.cpp>
 */

#include "rosbot2_entity.h"
#include "rosbot2_measures.h"

#include <argos3/core/simulator/entity/controllable_entity.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/core/simulator/space/space.h>

namespace argos {

   /****************************************/
   /****************************************/

   CROSbot2Entity::CROSbot2Entity() :
      CComposableEntity(nullptr),
      m_pcControllableEntity(nullptr),
      m_pcEmbodiedEntity(nullptr),
      m_pcWheeledEntity(nullptr) {}

   /****************************************/
   /****************************************/

   void CROSbot2Entity::Init(TConfigurationNode& t_tree) {
      try {
         CComposableEntity::Init(t_tree);
         m_pcEmbodiedEntity = new CEmbodiedEntity(this);
         AddComponent(*m_pcEmbodiedEntity);
         m_pcEmbodiedEntity->Init(GetNode(t_tree, "body"));
         /*
          * Two wheels at the effective separation stand for the four skid-steered ones, so that
          * the differential_steering sensor reports the axis length the dynamics use.
          */
         m_pcWheeledEntity = new CWheeledEntity(this, "wheels_0", 2);
         AddComponent(*m_pcWheeledEntity);
         m_pcWheeledEntity->SetWheel(0, CVector3(0.0,  ROSBOT2_EFFECTIVE_WHEEL_SEPARATION * 0.5, 0.0), ROSBOT2_WHEEL_RADIUS);
         m_pcWheeledEntity->SetWheel(1, CVector3(0.0, -ROSBOT2_EFFECTIVE_WHEEL_SEPARATION * 0.5, 0.0), ROSBOT2_WHEEL_RADIUS);
         /* Last, so that sensors and actuators find the other components */
         m_pcControllableEntity = new CControllableEntity(this);
         AddComponent(*m_pcControllableEntity);
         m_pcControllableEntity->Init(GetNode(t_tree, "controller"));
         UpdateComponents();
      }
      catch(CARGoSException& ex) {
         THROW_ARGOSEXCEPTION_NESTED("Failed to initialize entity \"" << GetId() << "\".", ex);
      }
   }

   /****************************************/
   /****************************************/

   void CROSbot2Entity::Reset() {
      CComposableEntity::Reset();
      UpdateComponents();
   }

   /****************************************/
   /****************************************/

   REGISTER_ENTITY(CROSbot2Entity,
                   "rosbot2",
                   "argos3-rosbot2 contributors",
                   "1.0",
                   "The Husarion ROSbot 2 robot.",
                   "The ROSbot 2 (2R / 2 PRO) is a four-wheel skid-steer robot by Husarion with a\n"
                   "360-degree LiDAR and four time-of-flight range sensors. It is simulated as a\n"
                   "differential drive with Husarion's effective wheel separation. More information\n"
                   "is available at https://husarion.com/manuals/rosbot/\n\n"
                   "REQUIRED XML CONFIGURATION\n\n"
                   "  <arena ...>\n"
                   "    ...\n"
                   "    <rosbot2 id=\"rb0\">\n"
                   "      <body position=\"0.4,2.3,0\" orientation=\"45,0,0\" />\n"
                   "      <controller config=\"mycntrl\" />\n"
                   "    </rosbot2>\n"
                   "    ...\n"
                   "  </arena>\n\n"
                   "The 'id' attribute is necessary and must be unique among the entities. If two\n"
                   "entities share the same id, initialization aborts.\n"
                   "The 'body/position' attribute specifies the position of the bottom point of the\n"
                   "ROSbot 2 in the arena. When the robot is untranslated and unrotated, the\n"
                   "bottom point is in the origin and it is defined as the middle point between\n"
                   "the four wheels on the XY plane and the lowest point of the robot on the Z\n"
                   "axis, that is the point where the wheels touch the floor. The attribute values\n"
                   "are in the X,Y,Z order.\n"
                   "The 'body/orientation' attribute specifies the orientation of the ROSbot 2. All\n"
                   "rotations are performed with respect to the bottom point. The order of the\n"
                   "angles is Z,Y,X, which means that the first number corresponds to the rotation\n"
                   "around the Z axis, the second around Y and the last around X. This reflects\n"
                   "the internal convention used in ARGoS, in which rotations are performed in\n"
                   "that order. Angles are expressed in degrees. When the robot is unrotated, it\n"
                   "is oriented along the X axis.\n"
                   "The 'controller/config' attribute is used to assign a controller to the\n"
                   "ROSbot 2. The value of the attribute must be set to the id of a previously\n"
                   "defined controller. Controllers are defined in the <controllers> XML subtree.\n\n"
                   "OPTIONAL XML CONFIGURATION\n\n"
                   "None.\n",
                   "Usable"
      );

   /****************************************/
   /****************************************/

   REGISTER_STANDARD_SPACE_OPERATIONS_ON_COMPOSABLE(CROSbot2Entity);

   /****************************************/
   /****************************************/

}
