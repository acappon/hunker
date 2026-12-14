# Add this line to silence the ABI notes
add_compile_options("-Wno-psabi")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

cmake_minimum_required(VERSION 3.5)
project(robot)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

# Set the directory containing ament_cmakeConfig.cmake
set(ament_cmake_DIR "/opt/ros/jazzy/share/ament_cmake/cmake")
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
include_directories(${rclcpp_INCLUDE_DIRS})
include_directories(${sensor_msgs_INCLUDE_DIRS})

# Find the lgpio library
find_package(lgpio REQUIRED)
add_executable(RobotNode src/main.cpp src/RobotNode.cpp src/FaultIndicator.cpp src/MyGpio.cpp src/BalanceDrive.cpp src/Robot.cpp src/SparkMaxCan.cpp src/ControllerLinkProbe.cpp src/RunLogger.cpp)
ament_target_dependencies(RobotNode rclcpp std_msgs sensor_msgs)

# Build id written at the top of each run log (git hash, "+dirty" if uncommitted changes).
execute_process(COMMAND git describe --always --dirty=+dirty
                WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                OUTPUT_VARIABLE HUNKER_GIT_REV OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
target_compile_definitions(RobotNode PRIVATE HUNKER_GIT_REV="${HUNKER_GIT_REV}")

# Link against the lgpio library
target_include_directories(RobotNode PRIVATE ${LGPIO_INCLUDE_DIRS})
# libdbus for the controller link probe (BlueZ GATT reads)
find_package(PkgConfig REQUIRED)
pkg_check_modules(DBUS REQUIRED dbus-1)
target_include_directories(RobotNode PRIVATE ${DBUS_INCLUDE_DIRS})
target_link_libraries(RobotNode ${LGPIO_LIBRARIES} ${DBUS_LIBRARIES})

# Standalone SPARK MAX bench tool (no ROS) using our own SocketCAN driver
add_executable(spark_bench src/SparkMaxCan.cpp tools/spark_bench.cpp)

set(CMAKE_BUILD_TYPE Debug)

set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -g")

install(TARGETS
  RobotNode
  spark_bench
  DESTINATION lib/${PROJECT_NAME})

ament_package()