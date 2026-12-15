cmake_minimum_required(VERSION 3.16)
project(argos3_rosbot2 CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ARGoS REQUIRED)
include_directories(${ARGOS_INCLUDE_DIRS})
link_directories(${ARGOS_LIBRARY_DIR})

# By default, install next to ARGoS's own plugins, the only place argos3 looks without ARGOS_PLUGIN_PATH
# (unless another project builds this one with add_subdirectory)
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT AND CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  get_filename_component(ARGOS_PREFIX "${ARGOS_LIBRARY_DIR}/../.." ABSOLUTE)
  set(CMAKE_INSTALL_PREFIX "${ARGOS_PREFIX}" CACHE PATH "Install prefix" FORCE)
endif()

set(ROSBOT2_DIR src/argos3/plugins/robots/rosbot2)
set(ROSBOT2_SOURCES
  ${ROSBOT2_DIR}/control_interface/ci_rosbot2_lidar_sensor.cpp
  ${ROSBOT2_DIR}/control_interface/ci_rosbot2_tof_sensor.cpp
  ${ROSBOT2_DIR}/simulator/rosbot2_entity.cpp
  ${ROSBOT2_DIR}/simulator/dynamics2d_rosbot2_model.cpp
  ${ROSBOT2_DIR}/simulator/rosbot2_lidar_default_sensor.cpp
  ${ROSBOT2_DIR}/simulator/rosbot2_tof_default_sensor.cpp)
set(ROSBOT2_LIBRARIES
  argos3core_simulator
  argos3plugin_simulator_entities
  argos3plugin_simulator_genericrobot
  argos3plugin_simulator_dynamics2d)
if(ARGOS_QTOPENGL_FOUND)
  list(APPEND ROSBOT2_SOURCES ${ROSBOT2_DIR}/simulator/qtopengl_rosbot2.cpp)
  list(APPEND ROSBOT2_LIBRARIES argos3plugin_simulator_qtopengl)
else()
  message(STATUS "Qt-OpenGL not found: the ROSbot 2 will not be drawn in the ARGoS window")
endif()

add_library(argos3plugin_simulator_rosbot2 SHARED ${ROSBOT2_SOURCES})
# PUBLIC: controllers that link the plugin find its control-interface headers
target_include_directories(argos3plugin_simulator_rosbot2 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(argos3plugin_simulator_rosbot2 ${ROSBOT2_LIBRARIES} ${ARGOS_LDFLAGS})

install(TARGETS argos3plugin_simulator_rosbot2 LIBRARY DESTINATION lib/argos3)
install(DIRECTORY src/argos3/ DESTINATION include/argos3 FILES_MATCHING PATTERN "*.h")

enable_testing()
add_subdirectory(tests)
