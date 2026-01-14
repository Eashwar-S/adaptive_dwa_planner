#pragma once

#include "adaptive_dwa/planner/DWAPlanner.hpp"
#include "sensors/SensorAdapter.hpp"
#include "costmap/PredictedObstacleLayer.hpp"
#include <nav2_core/controller.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <memory>
#include <string>
#include <vector>
#include <mutex>

namespace adaptive_dwa {

enum class RobotType {
  DIFF_DRIVE,
  OMNIDIRECTIONAL,
  ACKERMANN
};

struct ControllerConfig {
  double sim_time;
  double sim_granularity;
  double min_lookahead;
  double max_lookahead;
  double lookahead_dist;
  int vx_samples;
  int vth_samples;
  double max_vel_x;
  double min_vel_x;
  double max_vel_y;
  double min_vel_y;
  double max_vel_theta;
  double min_vel_theta;
  double acc_lim_x;
  double acc_lim_y;
  double acc_lim_theta;
  double decel_lim_x;
  double decel_lim_y;
  double decel_lim_theta;
  double goal_distance_bias;
  double path_distance_bias;
  double obstacle_cost_bias;
  double alignment_cost_bias;
  double rotation_stopped_vel;
  double trans_stopped_vel;
  bool use_dwa;
  RobotType robot_type;
};

class AdaptiveDWAController : public nav2_core::Controller {
public:
  AdaptiveDWAController();
  ~AdaptiveDWAController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  void setPlan(const nav_msgs::msg::Path & path) override;

protected:
  void getParams();
  void configureDWAPlanner();
  void setupSensorCallbacks();
  bool isGoalReached(const geometry_msgs::msg::PoseStamped & pose,
                     nav2_core::GoalChecker * goal_checker);
  void pruneGlobalPlan(const geometry_msgs::msg::PoseStamped & pose);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_;
  rclcpp::Logger logger_ {rclcpp::get_logger("AdaptiveDWAController")};
  std::string plugin_name_;

  std::shared_ptr<DWAPlanner> planner_;
  std::vector<std::shared_ptr<SensorAdapter>> sensor_adapters_;
  std::shared_ptr<PredictedObstacleLayer> obstacle_layer_;

  nav_msgs::msg::Path global_plan_;
  std::mutex global_plan_mutex_;

  double speed_limit_;
  bool speed_limit_percentage_;

  ControllerConfig config_;
  double dist_threshold_;
  int min_global_plan_complete_size_;

  rclcpp::Time last_plan_time_;
  rclcpp::Duration plan_timeout_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;

  std::vector<geometry_msgs::msg::PoseStamped> transformed_plan_;
};

}
