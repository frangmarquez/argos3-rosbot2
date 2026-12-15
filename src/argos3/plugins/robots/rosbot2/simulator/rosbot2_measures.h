/**
 * @file <argos3/plugins/robots/rosbot2/simulator/rosbot2_measures.h>
 *
 * Measures of the Husarion ROSbot 2 (ROSbot 2R / 2 PRO chassis), in meters, kilograms and
 * seconds. Axes follow ROS REP 103 (x forward, y left, z up); the origin is on the ground,
 * below the centre of the wheel base (base_link in Husarion's URDF).
 *
 * Sources (read 2026-12-15):
 *  [URDF] github.com/husarion/rosbot_ros, tag "humble" (fe7ad11),
 *         rosbot_description/urdf/rosbot/{body,wheel}.urdf.xacro
 *  [CTRL] same tag, rosbot_controller/config/rosbot/controllers.yaml
 *  [HCD]  github.com/husarion/husarion_components_description, branch "ros2" (bfe264c),
 *         husarion_components_description/urdf/slamtec_rplidar.urdf.xacro
 *  [MAN]  https://husarion.com/manuals/rosbot/ (Specification and Components tables)
 *  [FW]   github.com/husarion/rosbot_ros2_firmware, main (2f0351a), src/ranges.cpp and
 *         src/microros.cpp: the ROSbot 2R's firmware, which publishes the range topics
 *  [DRV]  github.com/Slamtec/sllidar_ros2, main (3430009), src/sllidar_node.cpp: the LiDAR driver
 */

#ifndef ROSBOT2_MEASURES_H
#define ROSBOT2_MEASURES_H

#include <argos3/core/utility/datatypes/datatypes.h>

namespace argos {

   /* Standard (not mecanum) wheels [URDF] */
   inline constexpr Real ROSBOT2_WHEEL_RADIUS = 0.0425;
   inline constexpr Real ROSBOT2_WHEEL_WIDTH  = 0.036;
   /* Distance between the front and rear axles [URDF] */
   inline constexpr Real ROSBOT2_WHEELBASE    = 0.106;
   /* Distance between the left and right wheel centres [URDF] */
   inline constexpr Real ROSBOT2_TRACK        = 0.192;

   /*
    * The four skid-steered wheels are simulated as a differential drive with the effective
    * wheel separation Husarion's own controller uses: wheel_separation 0.186 m times
    * wheel_separation_multiplier 1.36 [CTRL].
    */
   inline constexpr Real ROSBOT2_EFFECTIVE_WHEEL_SEPARATION = 0.186 * 1.36;

   /* Maximum wheel speed, from the maximum translational velocity 1.0 m/s [MAN, CTRL] */
   inline constexpr Real ROSBOT2_MAX_WHEEL_SPEED = 1.0;

   /*
    * Husarion's controller limits the commanded twist 100 times a second [CTRL]: at most 1.0 m/s
    * and 3.14 rad/s, changing by at most 1.0 m/s^2 and 4.0 rad/s^2.
    */
   inline constexpr Real ROSBOT2_MAX_LINEAR_SPEED        = 1.0;
   inline constexpr Real ROSBOT2_MAX_ANGULAR_SPEED       = 3.14;
   inline constexpr Real ROSBOT2_MAX_LINEAR_ACCELERATION  = 1.0;
   inline constexpr Real ROSBOT2_MAX_ANGULAR_ACCELERATION = 4.0;

   /* Chassis: collision box 0.197 x 0.150 x 0.080 m, centred 0.020 m above the wheel axis [URDF] */
   inline constexpr Real ROSBOT2_CHASSIS_LENGTH    = 0.197;
   inline constexpr Real ROSBOT2_CHASSIS_WIDTH     = 0.150;
   inline constexpr Real ROSBOT2_CHASSIS_HEIGHT    = 0.080;
   inline constexpr Real ROSBOT2_CHASSIS_ELEVATION = ROSBOT2_WHEEL_RADIUS + 0.020 - ROSBOT2_CHASSIS_HEIGHT * 0.5;

   /* Footprint used for collisions: chassis length times the outer width of the wheels */
   inline constexpr Real ROSBOT2_LENGTH = ROSBOT2_CHASSIS_LENGTH;
   inline constexpr Real ROSBOT2_WIDTH  = ROSBOT2_TRACK + ROSBOT2_WHEEL_WIDTH;
   /* Height and mass with camera and LiDAR, ROSbot 2R [MAN] */
   inline constexpr Real ROSBOT2_HEIGHT = 0.216;
   inline constexpr Real ROSBOT2_MASS   = 2.84;

   /*
    * Force and torque limits of the drive: four gear motors with a stall torque of
    * 2.9 kg cm = 0.284 N m each [MAN], at the wheel radius, and that force at half the track.
    */
   inline constexpr Real ROSBOT2_MAX_FORCE  = 4.0 * 2.9 * 9.81 * 0.01 / ROSBOT2_WHEEL_RADIUS;
   inline constexpr Real ROSBOT2_MAX_TORQUE = ROSBOT2_MAX_FORCE * ROSBOT2_TRACK * 0.5;

   /*
    * LiDAR scan plane: the cover is 0.0603 m above the wheel axis [URDF], the LiDAR sits
    * 0.02 m forward on it and scans 0.031 m above its base [HCD, RPLIDAR A2M12 and A3].
    */
   inline constexpr Real ROSBOT2_LIDAR_X = 0.02;
   inline constexpr Real ROSBOT2_LIDAR_Z = ROSBOT2_WHEEL_RADIUS + 0.0603 + 0.031;
   /* Defaults: RPLIDAR A2M12 of the ROSbot 2R [MAN], with Husarion's simulation values [HCD] */
   inline constexpr UInt32 ROSBOT2_LIDAR_SAMPLES   = 1600;
   inline constexpr Real   ROSBOT2_LIDAR_RANGE_MIN = 0.2;
   inline constexpr Real   ROSBOT2_LIDAR_RANGE_MAX = 12.0;

   /* VL53L0X time-of-flight range sensors: mount (relative to base_link) and yaw [URDF] */
   struct SROSbot2ToFMount {
      const char* Label;
      Real X, Y, Z;
      Real YawDegrees;
   };
   inline constexpr SROSbot2ToFMount ROSBOT2_TOF_MOUNTS[] = {
      {"fl",  0.0926,  0.05, ROSBOT2_WHEEL_RADIUS + 0.015,   12.5},
      {"fr",  0.0926, -0.05, ROSBOT2_WHEEL_RADIUS + 0.015,  -12.5},
      {"rl", -0.0926,  0.05, ROSBOT2_WHEEL_RADIUS + 0.0115, 167.5},
      {"rr", -0.0926, -0.05, ROSBOT2_WHEEL_RADIUS + 0.0115, 192.5},
   };
   /*
    * The firmware publishes the four ranges together every 0.2 s, as NaN outside 0.01-0.90 m,
    * with a field of view of 0.26 rad [FW]. The VL53L0X itself can reach 2 m [MAN].
    */
   inline constexpr Real ROSBOT2_TOF_RANGE_MIN     = 0.01;
   inline constexpr Real ROSBOT2_TOF_RANGE_MAX     = 0.90;
   inline constexpr Real ROSBOT2_TOF_FIELD_OF_VIEW = 0.26;
   inline constexpr Real ROSBOT2_TOF_PERIOD        = 0.2;

}

#endif
