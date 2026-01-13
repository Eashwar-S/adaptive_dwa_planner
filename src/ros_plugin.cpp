#include "adaptive_dwa/ros/DWAPlugin.hpp"
#include <nav2_core/exceptions.hpp>
#include <nav2_util/geometry_utils.hpp>
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(adaptive_dwa::DWAPlugin, nav2_core::Controller)

namespace adaptive_dwa {

DWAPlugin::DWAPlugin()
  : speed_limit_(0.0), speed_limit_percentage_(false) {
}

void DWAPlugin::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {

  node_ = parent;
  auto node = node_.lock();
  logger_ = node->get_logger();
  plugin_name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();

  planner_ = std::make_shared<DWAPlanner>();
  
  getParams();

  DWAConfig config;
  config.sim_time = node->declare_parameter(plugin_name_ + ".sim_time", 1.7);
  config.sim_granularity = node->declare_parameter(plugin_name_ + ".sim_granularity", 0.025);
  config.vx_samples = static_cast<int>(node->declare_parameter(plugin_name_ + ".vx_samples", 20));
  config.vth_samples = static_cast<int>(node->declare_parameter(plugin_name_ + ".vth_samples", 20));
  config.max_vel_x = node->declare_parameter(plugin_name_ + ".max_vel_x", 0.5);
  config.min_vel_x = node->declare_parameter(plugin_name_ + ".min_vel_x", 0.0);
  config.max_vel_theta = node->declare_parameter(plugin_name_ + ".max_vel_theta", 1.0);
  config.min_vel_theta = node->declare_parameter(plugin_name_ + ".min_vel_theta", -1.0);
  config.acc_lim_x = node->declare_parameter(plugin_name_ + ".acc_lim_x", 0.5);
  config.acc_lim_theta = node->declare_parameter(plugin_name_ + ".acc_lim_theta", 0.5);
  config.goal_distance_bias = node->declare_parameter(plugin_name_ + ".goal_distance_bias", 32.0);
  config.obstacle_cost_bias = node->declare_parameter(plugin_name_ + ".obstacle_cost_bias", 0.01);
  config.path_distance_bias = node->declare_parameter(plugin_name_ + ".path_distance_bias", 0.0);

  config_ = config;

  if (!planner_->configure(config_)) {
    RCLCPP_ERROR(logger_, "Failed to configure DWA planner");
    throw nav2_core::PlannerException("Failed to configure DWA planner");
  }

  RCLCPP_INFO(logger_, "DWA Plugin configured successfully");
}

void DWAPlugin::cleanup() {
  RCLCPP_INFO(logger_, "Cleaning up DWA Plugin");
  if (planner_) {
    planner_->cleanup();
  }
}

void DWAPlugin::activate() {
  RCLCPP_INFO(logger_, "Activating DWA Plugin");
  if (planner_) {
    planner_->activate();
  }
}

void DWAPlugin::deactivate() {
  RCLCPP_INFO(logger_, "Deactivating DWA Plugin");
  if (planner_) {
    planner_->deactivate();
  }
}

geometry_msgs::msg::TwistStamped DWAPlugin::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker) {

  if (!planner_) {
    throw nav2_core::PlannerException("DWA planner not initialized");
  }

  auto cmd_vel = planner_->computeVelocityCommands(pose, velocity, global_plan_, costmap_ros_);

  geometry_msgs::msg::TwistStamped cmd_stamped;
  cmd_stamped.header.stamp = node_.lock()->now();
  cmd_stamped.header.frame_id = costmap_ros_->getGlobalFrameID();
  cmd_stamped.twist = cmd_vel;

  return cmd_stamped;
}

void DWAPlugin::setSpeedLimit(const double & speed_limit, const bool & percentage) {
  speed_limit_ = speed_limit;
  speed_limit_percentage_ = percentage;
}

void DWAPlugin::setPlan(const nav_msgs::msg::Path & path) {
  global_plan_.clear();
  for (const auto & pose : path.poses) {
    global_plan_.push_back(pose);
  }
  if (planner_) {
    planner_->setPlan(global_plan_);
  }
}

void DWAPlugin::getParams() {
}

}
