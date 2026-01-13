#pragma once

#include "planner/DWAPlanner.hpp"
#include <nav2_core/controller.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <memory>
#include <string>

namespace adaptive_dwa {

class DWAPlugin : public nav2_core::Controller {
public:
  DWAPlugin();
  ~DWAPlugin() override = default;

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

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_;
  rclcpp::Logger logger_ {rclcpp::get_logger("DWAPlugin")};
  std::string plugin_name_;

  std::shared_ptr<DWAPlanner> planner_;
  std::vector<geometry_msgs::msg::PoseStamped> global_plan_;

  double speed_limit_;
  bool speed_limit_percentage_;

  DWAConfig config_;
};

}
