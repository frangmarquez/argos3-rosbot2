/**
 * @file <argos3/plugins/robots/rosbot2/simulator/rosbot2_entity.h>
 *
 * The Husarion ROSbot 2 entity.
 */

#ifndef ROSBOT2_ENTITY_H
#define ROSBOT2_ENTITY_H

namespace argos {
   class CControllableEntity;
   class CEmbodiedEntity;
   class CROSbot2Entity;
}

#include <argos3/core/simulator/entity/composable_entity.h>
#include <argos3/plugins/simulator/entities/wheeled_entity.h>

namespace argos {

   class CROSbot2Entity : public CComposableEntity {

   public:

      ENABLE_VTABLE();

   public:

      CROSbot2Entity();

      virtual void Init(TConfigurationNode& t_tree);

      virtual void Reset();

      inline CControllableEntity& GetControllableEntity() {
         return *m_pcControllableEntity;
      }

      inline CEmbodiedEntity& GetEmbodiedEntity() {
         return *m_pcEmbodiedEntity;
      }

      inline CWheeledEntity& GetWheeledEntity() {
         return *m_pcWheeledEntity;
      }

      virtual std::string GetTypeDescription() const {
         return "rosbot2";
      }

   private:

      CControllableEntity* m_pcControllableEntity;
      CEmbodiedEntity*     m_pcEmbodiedEntity;
      CWheeledEntity*      m_pcWheeledEntity;
   };

}

#endif
