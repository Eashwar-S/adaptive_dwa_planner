cmake_minimum_required(VERSION 3.20)
project(adaptive_dwa_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_common REQUIRED)
find_package(nav2_planner REQUIRED)
find_package(nav2_controller REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(cv_bridge REQUIRED)

find_package(CUDA QUIET)
if(CUDA_FOUND)
  message(STATUS "CUDA found: ${CUDA_VERSION}")
  enable_language(CUDA)
  set(CUDA_SEPARABLE_COMPILATION ON)
else()
  message(STATUS "CUDA not found - CPU-only build")
endif()

find_package(PCL 1.2 REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(include)

set(CORE_HEADERS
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
)

set(CORE_SOURCES
  src/DWAPlanner.cpp
  src/TrajectorySampler.cpp
  src/TrajectoryEvaluator.cpp
  src/CostFunction.cpp
  src/HardwareManager.cpp
  src/CpuBackend.cpp
  src/CpuPredictor.cpp
)

if(CUDA_FOUND)
  list(APPEND CORE_SOURCES
    src/GpuBackend.cu
    src/GpuPredictor.cu
  )
endif()

add_library(adaptive_dwa_core SHARED
  ${CORE_HEADERS}
  ${CORE_SOURCES}
)

target_include_directories(adaptive_dwa_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(adaptive_dwa_core
  rclcpp
  rclcpp_lifecycle
  geometry_msgs
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

if(CUDA_FOUND)
  target_include_directories(adaptive_dwa_core PRIVATE ${CUDA_INCLUDE_DIRS})
  target_link_libraries(adaptive_dwa_core ${CUDA_LIBRARIES})
endif()

add_library(predicted_obstacle_layer SHARED
  costmap/PredictedObstacleLayer.hpp
  costmap/PredictedObstacleLayer.cpp
)

target_include_directories(predicted_obstacle_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(predicted_obstacle_layer
  rclcpp
  rclcpp_lifecycle
  nav2_costmap_2d
  nav2_util
  nav2_msgs
  geometry_msgs
  sensor_msgs
  tf2
  tf2_ros
  pluginlib
)

target_link_libraries(predicted_obstacle_layer
  adaptive_dwa_core
)

add_library(sensor_adapters SHARED
  sensors/SensorAdapter.hpp
  sensors/SensorAdapter.cpp
  sensors/LaserAdapter.hpp
  sensors/LaserAdapter.cpp
  sensors/CameraAdapter.hpp
  sensors/CameraAdapter.cpp
  sensors/DepthAdapter.hpp
  sensors/DepthAdapter.cpp
)

target_include_directories(sensor_adapters PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(sensor_adapters
  rclcpp
  geometry_msgs
  sensor_msgs
  laser_geometry
  pcl_ros
  cv_bridge
  tf2
  tf2_ros
  PCL::PCL
  OpenCV::OpenCV
)

target_link_libraries(sensor_adapters
  adaptive_dwa_core
)

add_library(adaptive_dwa_controller SHARED
  nav2_plugins/AdaptiveDWAController.hpp
  nav2_plugins/AdaptiveDWAController.cpp
)

target_include_directories(adaptive_dwa_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(adaptive_dwa_controller
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav2_msgs
  nav2_controller
  geometry_msgs
  sensor_msgs
  pluginlib
  tf2
  tf2_geometry_msgs
  tf2_ros
)

target_link_libraries(adaptive_dwa_controller
  adaptive_dwa_core
  sensor_adapters
  predicted_obstacle_layer
)

add_library(adaptive_dwa_planner_plugin SHARED
  nav2_plugins/AdaptiveDWAPlanner.hpp
  nav2_plugins/AdaptiveDWAPlanner.cpp
)

target_include_directories(adaptive_dwa_planner_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(adaptive_dwa_planner_plugin
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav2_msgs
  nav2_planner
  geometry_msgs
  nav_msgs
  pluginlib
  tf2
  tf2_geometry_msgs
  tf2_ros
)

target_link_libraries(adaptive_dwa_planner_plugin
  adaptive_dwa_core
  sensor_adapters
)

pluginlib_export_plugin_description_file(nav2_core nav2_plugins/plugin.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap/plugin.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  
  ament_add_gtest(test_sampler test/unit/test_sampler.cpp)
  target_link_libraries(test_sampler adaptive_dwa_core)
  ament_target_dependencies(test_sampler rclcpp)
  
  ament_add_gtest(test_evaluator test/unit/test_evaluator.cpp)
  target_link_libraries(test_evaluator adaptive_dwa_core)
  ament_target_dependencies(test_evaluator rclcpp)
  
  ament_add_gtest(test_predictor test/unit/test_predictor.cpp)
  target_link_libraries(test_predictor adaptive_dwa_core)
  ament_target_dependencies(test_predictor rclcpp)
  
  ament_add_gtest(test_hardware_manager test/unit/test_hardware_manager.cpp)
  target_link_libraries(test_hardware_manager adaptive_dwa_core)
  ament_target_dependencies(test_hardware_manager rclcpp)
  
  ament_add_gtest(test_costmap_layer test/unit/test_costmap_layer.cpp)
  target_link_libraries(test_costmap_layer predicted_obstacle_layer adaptive_dwa_core)
  ament_target_dependencies(test_costmap_layer rclcpp nav2_costmap_2d nav2_util)
  
  ament_add_gtest(test_nav2_controller test/integration/test_nav2_controller.cpp)
  target_link_libraries(test_nav2_controller adaptive_dwa_controller adaptive_dwa_core sensor_adapters)
  ament_target_dependencies(test_nav2_controller rclcpp nav2_core nav2_costmap_2d nav2_util nav2_msgs)
  
  ament_add_gtest(test_nav2_planner test/integration/test_nav2_planner.cpp)
  target_link_libraries(test_nav2_planner adaptive_dwa_planner_plugin adaptive_dwa_core sensor_adapters)
  ament_target_dependencies(test_nav2_planner rclcpp nav2_core nav2_costmap_2d nav2_util nav2_msgs nav_msgs)
  
  ament_add_gtest(test_sensor_pipeline test/integration/test_sensor_pipeline.cpp)
  target_link_libraries(test_sensor_pipeline sensor_adapters adaptive_dwa_core)
  ament_target_dependencies(test_sensor_pipeline rclcpp geometry_msgs sensor_msgs laser_geometry pcl_ros)
  
  add_executable(dynabarn_runner benchmarks/dynabarn_runner.cpp)
  target_link_libraries(dynabarn_runner adaptive_dwa_controller adaptive_dwa_planner_plugin adaptive_dwa_core)
  ament_target_dependencies(dynabarn_runner rclcpp nav2_core nav2_costmap_2d nav2_util nav2_msgs)
  
  add_executable(nav2_benchmark benchmarks/nav2_benchmark.cpp)
  target_link_libraries(nav2_benchmark adaptive_dwa_controller adaptive_dwa_planner_plugin adaptive_dwa_core)
  ament_target_dependencies(nav2_benchmark rclcpp nav2_core nav2_costmap_2d nav2_util nav2_msgs)
endif()

install(DIRECTORY include/ DESTINATION include/)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config/)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch/)

ament_package()
