cmake_minimum_required(VERSION 3.20)
project(adaptive_dwa_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(CUDA QUIET)
if(CUDA_FOUND)
  message(STATUS "CUDA found: ${CUDA_VERSION}")
  enable_language(CUDA)
  set(CUDA_SEPARABLE_COMPILATION ON)
else()
  message(STATUS "CUDA not found - CPU-only build")
endif()

include_directories(include)

set(PLANNER_HEADERS
  include/adaptive_dwa/planner/DWAPlanner.hpp
  include/adaptive_dwa/planner/TrajectorySampler.hpp
  include/adaptive_dwa/planner/TrajectoryEvaluator.hpp
  include/adaptive_dwa/planner/CostFunction.hpp
  include/adaptive_dwa/planner/HardwareManager.hpp
  include/adaptive_dwa/planner/ComputeBackend.hpp
  include/adaptive_dwa/planner/CpuBackend.hpp
  include/adaptive_dwa/planner/GpuBackend.hpp
  include/adaptive_dwa/prediction/Predictor.hpp
  include/adaptive_dwa/prediction/CpuPredictor.hpp
  include/adaptive_dwa/prediction/GpuPredictor.hpp
  include/adaptive_dwa/ros/DWAPlugin.hpp
)

set(PLANNER_SOURCES
  src/DWAPlanner.cpp
  src/CpuBackend.cpp
  src/CpuPredictor.cpp
  src/ros_plugin.cpp
)

if(CUDA_FOUND)
  list(APPEND PLANNER_SOURCES
    src/GpuBackend.cu
    src/GpuPredictor.cu
  )
endif()

add_library(adaptive_dwa_planner_core SHARED
  ${PLANNER_HEADERS}
  ${PLANNER_SOURCES}
)

target_include_directories(adaptive_dwa_planner_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(adaptive_dwa_planner_core
  rclcpp
  rclcpp_action
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav2_msgs
  geometry_msgs
  sensor_msgs
  pluginlib
  tf2
  tf2_geometry_msgs
  tf2_ros
)

if(CUDA_FOUND)
  target_include_directories(adaptive_dwa_planner_core PRIVATE ${CUDA_INCLUDE_DIRS})
  target_link_libraries(adaptive_dwa_planner_core ${CUDA_LIBRARIES})
endif()

add_library(adaptive_dwa_planner_plugin SHARED
  src/ros_plugin.cpp
  include/adaptive_dwa/ros/DWAPlugin.hpp
)

target_include_directories(adaptive_dwa_planner_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(adaptive_dwa_planner_plugin
  rclcpp
  nav2_core
  nav2_costmap_2d
  nav2_util
  pluginlib
)

target_link_libraries(adaptive_dwa_planner_plugin
  adaptive_dwa_planner_core
)

pluginlib_export_plugin_description_file(nav2_core plugins.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  
  ament_add_gtest(test_sampler test/test_sampler.cpp)
  target_link_libraries(test_sampler adaptive_dwa_planner_core)
  
  ament_add_gtest(test_evaluator test/test_evaluator.cpp)
  target_link_libraries(test_evaluator adaptive_dwa_planner_core)
  
  ament_add_gtest(test_predictor test/test_predictor.cpp)
  target_link_libraries(test_predictor adaptive_dwa_planner_core)
  
  ament_add_gtest(test_hardware_manager test/test_hardware_manager.cpp)
  target_link_libraries(test_hardware_manager adaptive_dwa_planner_core)
endif()

ament_package()
