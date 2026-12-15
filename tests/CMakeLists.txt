# Each test runs argos3 headless on one ROSbot 2 at the origin, facing +x, among the given boxes.
# The robot drives at LEFT/RIGHT wheel speeds (cm/s, as the differential_steering actuator takes
# them) and, at control step STEP (10 steps per second), compares EXPECT, a Lua table body of
# x, y (m), yaw (rad), lidar_{front,left,back,right} and tof_{fl,fr,rl,rr} (m), within TOLERANCE.
find_program(ARGOS3 argos3 REQUIRED)

function(rosbot2_test NAME LEFT RIGHT STEP TOLERANCE EXPECT BOXES)
  configure_file(scenario.argos.in ${NAME}.argos @ONLY)
  configure_file(check.lua.in ${NAME}.lua @ONLY)
  add_test(NAME ${NAME} COMMAND ${ARGOS3} -n -z -c ${CMAKE_CURRENT_BINARY_DIR}/${NAME}.argos)
  set_tests_properties(${NAME} PROPERTIES
    ENVIRONMENT "ARGOS_PLUGIN_PATH=$<TARGET_FILE_DIR:argos3plugin_simulator_rosbot2>"
    PASS_REGULAR_EXPRESSION "ROSBOT2_TEST_PASS")
endfunction()

# A tall wall whose near face is 0.45 m ahead, and a 0.1 m high box whose near face is 0.3 m behind
set(WALL [[<box id="wall" size="0.1,2,0.5" movable="false"><body position="0.5,0,0" orientation="0,0,0" /></box>]])
set(LOW_BOX [[<box id="low" size="0.1,1,0.1" movable="false"><body position="-0.35,0,0" orientation="0,0,0" /></box>]])
# A post whose near face is 0.15 m to the left, closer than the LiDAR's range_min
set(POST [[<box id="post" size="0.2,0.1,0.5" movable="false"><body position="0,0.2,0" orientation="0,0,0" /></box>]])

# Ideal values within tolerance. Husarion's controller limits the twist to 1 m/s and 3.14 rad/s and
# its changes to 1 m/s^2 and 4 rad/s^2, so reaching a speed v at acceleration a loses v^2 / 2a;
# dynamics2d starts moving one 0.01 s sub-step late.
# 0.2 m/s for 5 s: 1 m, less 0.02 m accelerating
rosbot2_test(drive 20 20 50 0.01 "x = 0.98, y = 0, yaw = 0" "")
# 1 m/s for 0.5 s: still accelerating, at 1 m/s^2
rosbot2_test(acceleration 100 100 5 0.01 "x = 0.12, y = 0" "")
# 2 m/s is capped at 1 m/s: 3 m in 3 s, less 0.5 m accelerating
rosbot2_test(speed_cap 200 200 30 0.02 "x = 2.49" "")
# Turning in place at 1 rad/s for 1 s, less 0.125 rad accelerating: the wheel speeds are +-1 rad/s
# times half the effective separation. Nothing is in range of the ToF sensors.
rosbot2_test(turn -12.648 12.648 10 0.02 "x = 0, y = 0, yaw = 0.87, tof_fl = nan, tof_rr = nan" "")
# 5 rad/s is capped at 3.14 rad/s: 3.14 rad in 1 s, less 1.23 rad accelerating
rosbot2_test(turn_cap -63.25 63.25 10 0.03 "x = 0, y = 0, yaw = 1.88" "")
# The robot stops with its front (0.0985 m ahead of its centre) against the wall
rosbot2_test(collision 20 20 50 0.01 "x = 0.3515, y = 0" "${WALL}")
# LiDAR from 0.02 m ahead of the centre, at 0.134 m: it misses the low box, and the post is closer
# than range_min, so no echo. ToF cones of 0.26 rad around 12.5 deg off the axis, from
# (+-0.0926, +-0.05): the beam closest to the axis, 12.5 - 7.45 deg off it, meets the wall
# (0.45 - 0.0926) / cos(5.05 deg) ahead and the low box (0.3 - 0.0926) / cos(5.05 deg) behind
rosbot2_test(sensors 0 0 1 0.001
  "lidar_front = 0.43, lidar_left = inf, lidar_back = inf, lidar_right = inf, tof_fl = 0.35879, tof_fr = 0.35879, tof_rl = 0.20821, tof_rr = 0.20821"
  "${WALL}${LOW_BOX}${POST}")

# A wrong expectation must fail, with a message that says why
rosbot2_test(wrong_expectation_fails 20 20 50 0.01 "x = 1.5" "")
set_tests_properties(wrong_expectation_fails PROPERTIES PASS_REGULAR_EXPRESSION "x: expected 1.5, measured 0.97")
