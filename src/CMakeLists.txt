# One package for everything that runs. Each folder is a library of its own, so
# the linker checks what may use what:
#
#   common ◄─ robot ◄─ lidar ◄─ perception ◄─ autonomy
#                 ▲──── control, motors, station
#
# These know nothing of ROS: they don't link it, so including it won't compile.
# ros_glue and the nodes do.

cmake_minimum_required(VERSION 3.22)
project(lance CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O3 -g1 -DNDEBUG")
# Fields left out of {.a = 1} keep their defaults: that is the point of them
add_compile_options(
    -Wall -Wextra -Wpedantic -Wno-missing-field-initializers)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(lance_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nanoflann REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(zlib-ng REQUIRED)
find_package(zenoh_cpp_vendor REQUIRED)
find_package(zenohc REQUIRED)
find_package(zenohcxx REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZSTD REQUIRED IMPORTED_TARGET libzstd)

# lance_library(name SOURCES ... USES ...)
function(lance_library name)
    cmake_parse_arguments(ARG "" "" "SOURCES;USES" ${ARGN})
    add_library(lance_${name} STATIC ${ARG_SOURCES})
    target_include_directories(lance_${name} PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(lance_${name} PUBLIC ${ARG_USES})
endfunction()

# lance_program(name SOURCES ... USES ...): installed where ros2 finds it
function(lance_program name)
    cmake_parse_arguments(ARG "" "" "SOURCES;USES" ${ARGN})
    add_executable(${name} ${ARG_SOURCES})
    target_link_libraries(${name} PRIVATE ${ARG_USES})
    install(TARGETS ${name} DESTINATION lib/${PROJECT_NAME})
endfunction()

# lance_test(module USES ...): <module>/test_<module>.cpp. Fast by default, which
# tools/repository/run_tests.py checks: under 1 s for each case. SLOW ones are left out of
# `pixi run test`. The limit here only ends what hangs.
function(lance_test file)
    if(NOT BUILD_TESTING)
        return()
    endif()
    cmake_parse_arguments(ARG "SLOW" "" "USES" ${ARGN})
    get_filename_component(name ${file} NAME_WE)
    set(tier fast)
    if(ARG_SLOW)
        set(tier slow)
    endif()
    ament_add_gtest(${name} ${file} TIMEOUT 60)
    target_link_libraries(${name} ${ARG_USES})
    get_filename_component(folder ${file} DIRECTORY)
    target_compile_definitions(
        ${name} PRIVATE
        TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/${folder}/test_data")
    set_tests_properties(${name} PROPERTIES LABELS "gtest;${tier}")
endfunction()

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
endif()

# CTRE's package, outside of our environment: src/motors/README.md
find_path(PHOENIX_INCLUDE ctre/phoenix6/TalonFX.hpp
    PATHS /usr/include/phoenix6 NO_DEFAULT_PATH)
set(PHOENIX_SOURCE motors/phoenix_missing.cpp)
if(PHOENIX_INCLUDE)
    set(PHOENIX_SOURCE motors/phoenix_motors.cpp)
    set(PHOENIX_TARGET phoenix6)
    add_library(phoenix6 INTERFACE)
    target_include_directories(phoenix6 SYSTEM INTERFACE ${PHOENIX_INCLUDE})
    target_link_directories(phoenix6 INTERFACE /usr/lib/phoenix6)
    target_link_libraries(phoenix6 INTERFACE CTRE_Phoenix6 CTRE_PhoenixTools)
    target_link_options(phoenix6 INTERFACE
        -Wl,--allow-shlib-undefined -Wl,-rpath,/usr/lib/phoenix6)
endif()

# --- Modules, without ROS -----------------------------------------------------
lance_library(common
    SOURCES common/log.cpp common/params.cpp common/profile.cpp
    USES Eigen3::Eigen yaml-cpp::yaml-cpp)
lance_library(robot
    SOURCES robot/robot_model.cpp robot/hopper_lift.cpp robot/arena.cpp
    USES lance_common)
lance_library(lidar
    SOURCES lidar/scan.cpp lidar/bench_scan.cpp lidar/filters/dust.cpp
        lidar/filters/ghost_filter.cpp
    USES lance_robot)
lance_library(sick
    SOURCES
        lidar/sick/imu/accelerometer_correction.cpp
        lidar/sick/turns/clock_estimator.cpp lidar/sick/connection/cola_client.cpp
        lidar/sick/driver.cpp lidar/sick/imu/imu_correction.cpp
        lidar/sick/imu/imu_timing.cpp lidar/sick/imu/orientation_correction.cpp
        lidar/sick/connection/session.cpp lidar/sick/turns/telegram.cpp
        lidar/sick/turns/turn_assembler.cpp lidar/sick/connection/udp_receiver.cpp
    USES lance_lidar zlib-ng::zlib)
lance_library(perception
    SOURCES
        perception/map/beam_index.cpp perception/map/sparse_map.cpp
        perception/map/surface.cpp perception/map/voxel_grid.cpp
        perception/odometry/odometry.cpp perception/odometry/orientation_track.cpp
        perception/pipeline.cpp perception/odometry/registration.cpp
        perception/odometry/search.cpp perception/odometry/surfaces.cpp
        perception/alignment/alignment.cpp perception/alignment/boards.cpp
        perception/terrain/cells.cpp perception/terrain/ground_level.cpp
        perception/terrain/hollows.cpp perception/terrain/terrain.cpp
    USES lance_lidar nanoflann::nanoflann)
lance_library(autonomy
    SOURCES
        autonomy/follower/follower.cpp autonomy/follower/navigator.cpp
        autonomy/follower/stuck.cpp autonomy/recover.cpp
        autonomy/localize.cpp autonomy/mission.cpp autonomy/tasks.cpp
        autonomy/planner/footprint.cpp
        autonomy/planner/ground.cpp autonomy/planner/moves.cpp
        autonomy/planner/planner.cpp autonomy/planner/search.cpp
        autonomy/work/dig.cpp autonomy/work/dump.cpp autonomy/work/strips.cpp
    USES lance_perception)
lance_library(control
    SOURCES control/modes.cpp control/motor_mapping.cpp control/stall.cpp
            control/hopper_load.cpp
    USES lance_robot)
lance_library(motors
    SOURCES motors/bench_motors.cpp ${PHOENIX_SOURCE}
    USES lance_robot ${PHOENIX_TARGET})
lance_library(station
    SOURCES station/controls.cpp station/score.cpp
    USES lance_robot)

# --- ROS ----------------------------------------------------------------------
lance_library(ros_glue
    SOURCES common/ros/node_base.cpp common/ros/convert.cpp
    USES lance_perception rclcpp::rclcpp ${lance_msgs_TARGETS}
        ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS})
lance_library(link
    SOURCES link/frame.cpp link/encoders.cpp link/scan_codec/scan_codec.cpp
    USES lance_ros_glue PkgConfig::ZSTD)

lance_program(lidar_node
    SOURCES lidar/lidar_node.cpp USES lance_ros_glue lance_sick)
lance_program(motor_node
    SOURCES motors/motor_node.cpp USES lance_ros_glue lance_motors)
lance_program(perception_node
    SOURCES perception/perception_node.cpp USES lance_ros_glue)
lance_program(autonomy_node
    SOURCES autonomy/autonomy_node.cpp USES lance_ros_glue lance_autonomy)
lance_program(control_node
    SOURCES control/control_node.cpp USES lance_ros_glue lance_control)
lance_program(operator_node
    SOURCES station/operator_node.cpp USES lance_ros_glue lance_station)
lance_program(foxglove_node
    SOURCES foxglove/foxglove_node.cpp foxglove/pictures.cpp
    USES lance_ros_glue ${nav_msgs_TARGETS} ${std_msgs_TARGETS}
        ${tf2_msgs_TARGETS} ${visualization_msgs_TARGETS})
lance_program(link_node
    SOURCES link/link_node.cpp USES lance_link zenohcxx::zenohc)

lance_program(describe
    SOURCES apps/describe.cpp
    USES lance_link lance_autonomy lance_control lance_station)
lance_program(score SOURCES apps/score.cpp USES lance_station)
lance_program(offline_replay
    SOURCES apps/offline_replay.cpp USES lance_link rosbag2_cpp::rosbag2_cpp)
lance_program(complete_2026_recording
    SOURCES apps/complete_2026_recording.cpp
    USES lance_ros_glue lance_sick rosbag2_cpp::rosbag2_cpp)

lance_program(train_scan_codec
    SOURCES link/scan_codec/train_scan_codec.cpp USES lance_link rosbag2_cpp::rosbag2_cpp)

# --- Tests --------------------------------------------------------------------
lance_test(common/test_common.cpp USES lance_common)
lance_test(robot/test_robot.cpp USES lance_robot)
lance_test(lidar/test_scan.cpp USES lance_lidar)
lance_test(lidar/sick/test_sick.cpp USES lance_sick)
lance_test(perception/test_pipeline.cpp USES lance_perception)
lance_test(autonomy/test_mission.cpp USES lance_autonomy)
lance_test(autonomy/planner/test_planner.cpp USES lance_autonomy)
lance_test(autonomy/follower/test_navigator.cpp USES lance_autonomy)
lance_test(control/test_control.cpp USES lance_control)
lance_test(station/test_station.cpp USES lance_station)
lance_test(link/test_link.cpp USES lance_link)

ament_package()
