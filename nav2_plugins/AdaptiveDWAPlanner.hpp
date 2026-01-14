#pragma once

#include "adaptive_dwa/planner/DWAPlanner.hpp"
#include "sensors/SensorAdapter.hpp"
#include <nav2_core/global_planner.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <memory>
#include <string>
#include <vector>
#include <mutex>

namespace adaptive_dwa {

struct GlobalPlannerConfig {
  double tolerance;
  double max_planning_time;
  int max_iterations;
  double step_size;
  double min_dist_from_robot;
  bool use_adaptive;
  bool use_prediction;
  double prediction_horizon;
  bool use_gpu;
};

class AdaptiveDWAPlanner : public nav2_core::GlobalPlanner {
public:
  AdaptiveDWAPlanner();
  ~AdaptiveDWAPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

protected:
  void getParams();
  bool makePlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    nav_msgs::msg::Path & plan);
  void simplifyPath(nav_msgs::msg::Path & plan);
  void smoothPath(nav_msgs::msg::Path & plan);
  bool isValid(const geometry_msgs::msg::Point & point);
  void getNeighbors(
    const geometry_msgs::msg::Point & current,
    std::vector<geometry_msgs::msg::Point> & neighbors);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_;
  rclcpp::Logger logger_ {rclcpp::get_logger("AdaptiveDWAPlanner")};
  std::string plugin_name_;

  std::shared_ptr<DWAPlanner> planner_;
  std::vector<std::shared_ptr<SensorAdapter>> sensor_adapters_;

  GlobalPlannerConfig config_;
  unsigned int map_size_x_;
  unsigned int map_size_y_;
  double resolution_;
  double origin_x_;
  double origin_y_;

  rclcpp::Clock clock_;
  rclcpp::Duration max_planning_time_;
};

}
