/**
 * @file <argos3/plugins/robots/rosbot2/simulator/rosbot2_tof_default_sensor.cpp>
 */

#include "rosbot2_tof_default_sensor.h"
#include "rosbot2_measures.h"
#include "rosbot2_ray_casting.h"

#include <argos3/core/simulator/entity/composable_entity.h>
#include <argos3/core/simulator/physics_engine/physics_engine.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace argos {

   /****************************************/
   /****************************************/

   void CROSbot2ToFDefaultSensor::SetRobot(CComposableEntity& c_entity) {
      try {
         m_pcEmbodiedEntity = &(c_entity.GetComponent<CEmbodiedEntity>("body"));
         m_pcControllableEntity = &(c_entity.GetComponent<CControllableEntity>("controller"));
      }
      catch(CARGoSException& ex) {
         THROW_ARGOSEXCEPTION_NESTED("Can't set robot for the ROSbot 2 time-of-flight sensor", ex);
      }
   }

   /****************************************/
   /****************************************/

   /* The cone is sampled by its axis and two rings of 8 beams, at half and at all of its
      half-angle: 9 cm apart at most at 0.9 m, so another ROSbot or a wall cannot slip through */
   static const UInt32 TOF_RING_BEAMS = 8;
   static const Real TOF_RINGS[] = {0.5, 1.0};

   /****************************************/
   /****************************************/

   void CROSbot2ToFDefaultSensor::Init(TConfigurationNode& t_tree) {
      try {
         CCI_ROSbot2ToFSensor::Init(t_tree);
         m_fRangeMin = ROSBOT2_TOF_RANGE_MIN;
         m_fRangeMax = ROSBOT2_TOF_RANGE_MAX;
         GetNodeAttributeOrDefault(t_tree, "range_min", m_fRangeMin, m_fRangeMin);
         GetNodeAttributeOrDefault(t_tree, "range_max", m_fRangeMax, m_fRangeMax);
         GetNodeAttributeOrDefault(t_tree, "noise_std_dev", m_fNoiseStdDev, m_fNoiseStdDev);
         GetNodeAttributeOrDefault(t_tree, "show_rays", m_bShowRays, m_bShowRays);
         if(m_fRangeMin < 0.0 || m_fRangeMax <= m_fRangeMin) {
            THROW_ARGOSEXCEPTION("Need 0 <= 'range_min' < 'range_max'");
         }
         if(m_fNoiseStdDev < 0.0) {
            THROW_ARGOSEXCEPTION("'noise_std_dev' cannot be negative");
         }
         if(m_fNoiseStdDev > 0.0) {
            m_pcRNG = CRandom::CreateRNG("argos");
         }
         m_vecStarts.clear();
         m_vecBeams.clear();
         m_vecReadings.clear();
         const Real fHalfAngle = ROSBOT2_TOF_FIELD_OF_VIEW * 0.5;
         for(const SROSbot2ToFMount& sMount : ROSBOT2_TOF_MOUNTS) {
            CRadians cYaw = ToRadians(CDegrees(sMount.YawDegrees));
            CVector3 cAxis(Cos(cYaw), Sin(cYaw), 0.0);
            CVector3 cSide(-Sin(cYaw), Cos(cYaw), 0.0);
            std::vector<CVector3> vecBeams = {cAxis};
            for(Real fRing : TOF_RINGS) {
               Real fOff = fHalfAngle * fRing;
               for(UInt32 k = 0; k < TOF_RING_BEAMS; ++k) {
                  CRadians cAround = CRadians::TWO_PI * k / TOF_RING_BEAMS;
                  vecBeams.push_back(cAxis * std::cos(fOff) +
                                     (cSide * Cos(cAround) + CVector3::Z * Sin(cAround)) * std::sin(fOff));
               }
            }
            m_vecStarts.emplace_back(sMount.X, sMount.Y, sMount.Z);
            m_vecBeams.push_back(vecBeams);
            m_vecReadings.push_back({sMount.Label, std::numeric_limits<Real>::quiet_NaN()});
         }
         m_unPeriodTicks = std::max<UInt32>(1, std::lround(ROSBOT2_TOF_PERIOD / CPhysicsEngine::GetSimulationClockTick()));
         m_unTicksToUpdate = 0;
      }
      catch(CARGoSException& ex) {
         THROW_ARGOSEXCEPTION_NESTED("Initialization error in the ROSbot 2 time-of-flight sensor", ex);
      }
   }

   /****************************************/
   /****************************************/

   void CROSbot2ToFDefaultSensor::Update() {
      /* The firmware publishes every ROSBOT2_TOF_PERIOD: in between, the last ranges stand */
      if(m_unTicksToUpdate > 0) {
         --m_unTicksToUpdate;
         return;
      }
      m_unTicksToUpdate = m_unPeriodTicks - 1;
      CControllableEntity* pcShowRays = m_bShowRays ? m_pcControllableEntity : nullptr;
      for(size_t i = 0; i < m_vecReadings.size(); ++i) {
         /* The closest echo within the cone */
         Real fRange = std::numeric_limits<Real>::infinity();
         for(const CVector3& cBeam : m_vecBeams[i]) {
            fRange = std::min(fRange, ROSbot2Range(*m_pcEmbodiedEntity, m_vecStarts[i], cBeam,
                                                   m_fRangeMax, pcShowRays));
         }
         if(fRange < m_fRangeMin || fRange > m_fRangeMax) {
            fRange = std::numeric_limits<Real>::quiet_NaN(); // as the firmware publishes it [FW]
         }
         else if(m_pcRNG != nullptr) {
            fRange += m_pcRNG->Gaussian(m_fNoiseStdDev);
         }
         m_vecReadings[i].Range = fRange;
      }
   }

   /****************************************/
   /****************************************/

   void CROSbot2ToFDefaultSensor::Reset() {
      for(SReading& sReading : m_vecReadings) {
         sReading.Range = std::numeric_limits<Real>::quiet_NaN();
      }
      m_unTicksToUpdate = 0;
   }

   /****************************************/
   /****************************************/

   REGISTER_SENSOR(CROSbot2ToFDefaultSensor,
                   "rosbot2_tof", "default",
                   "argos3-rosbot2 contributors",
                   "1.0",
                   "The ROSbot 2 time-of-flight range sensors.",
                   "The four VL53L0X range sensors of the ROSbot 2: front left (fl), front right\n"
                   "(fr), rear left (rl) and rear right (rr), each pointing 12.5 degrees outwards\n"
                   "from the robot's axis, about 0.055 m above the ground. In controllers, include\n"
                   "ci_rosbot2_tof_sensor.h. As the ROSbot 2R's firmware publishes them: each\n"
                   "range is the closest object within a cone of 0.26 rad, in meters; it is NaN\n"
                   "when nothing is within range_min..range_max; all four are refreshed every\n"
                   "0.2 s and hold their values in between.\n\n"
                   "REQUIRED XML CONFIGURATION\n\n"
                   "  <controllers>\n"
                   "    ...\n"
                   "    <my_controller ...>\n"
                   "      ...\n"
                   "      <sensors>\n"
                   "        ...\n"
                   "        <rosbot2_tof implementation=\"default\" />\n"
                   "        ...\n"
                   "      </sensors>\n"
                   "      ...\n"
                   "    </my_controller>\n"
                   "    ...\n"
                   "  </controllers>\n\n"
                   "OPTIONAL XML CONFIGURATION\n\n"
                   " - 'range_min', 'range_max': in meters (defaults 0.01 and 0.9, the firmware's;\n"
                   "   the manual quotes up to 2 m).\n"
                   " - 'noise_std_dev': standard deviation of a Gaussian noise added to every finite\n"
                   "   range, in meters (default 0; Husarion's Gazebo model uses 0.005).\n"
                   " - 'show_rays': draw the beams in the Qt-OpenGL visualization (default false).\n",
                   "Usable"
      );

   /****************************************/
   /****************************************/

}
