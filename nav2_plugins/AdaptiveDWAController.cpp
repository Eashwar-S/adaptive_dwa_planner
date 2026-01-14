#include "AdaptiveDWAController.hpp"
#include <nav2_core/exceptions.hpp>
#include <nav2_util/geometry_utils.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(adaptive_dwa::AdaptiveDWAController, nav2_core::Controller)

namespace adaptive_dwa {

AdaptiveDWAController::AdaptiveDWAController()
  : speed_limit_(0.0), speed_limit_percentage_(false) {
}

void AdaptiveDWAController::configure(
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

  getParams();
  configureDWAPlanner();
  setupSensorCallbacks();

  RCLCPP_INFO(logger_, "AdaptiveDWA Controller configured successfully");
}

void AdaptiveDWAController::getParams() {
  auto node = node_.lock();

  config_.sim_time = node->declare_parameter(plugin_name_ + ".sim_time", 1.7);
  config_.sim_granularity = node->declare_parameter(plugin_name_ + ".sim_granularity", 0.025);
  config_.min_lookahead = node->declare_parameter(plugin_name_ + ".min_lookahead", 0.3);
  config_.max_lookahead = node->declare_parameter(plugin_name_ + ".max_lookahead", 1.5);
  config_.lookahead_dist = node->declare_parameter(plugin_name_ + ".lookahead_dist", 0.6);
  config_.vx_samples = node->declare_parameter(plugin_name_ + ".vx_samples", 20);
  config_.vth_samples = node->declare_parameter(plugin_name_ + ".vth_samples", 20);
  config_.max_vel_x = node->declare_parameter(plugin_name_ + ".max_vel_x", 0.5);
  config_.min_vel_x = node->declare_parameter(plugin_name_ + ".min_vel_x", 0.0);
  config_.max_vel_y = node->declare_parameter(plugin_name_ + ".max_vel_y", 0.5);
  config_.min_vel_y = node->declare_parameter(plugin_name_ + ".min_vel_y", -0.5);
  config_.max_vel_theta = node->declare_parameter(plugin_name_ + ".max_vel_theta", 1.0);
  config_.min_vel_theta = node->declare_parameter(plugin_name_ + ".min_vel_theta", -1.0);
  config_.acc_lim_x = node->declare_parameter(plugin_name_ + ".acc_lim_x", 2.5);
  config_.acc_lim_y = node->declare_parameter(plugin_name_ + ".acc_lim_y", 2.5);
  config_.acc_lim_theta = node->declare_parameter(plugin_name_ + ".acc_lim_theta", 3.2);
  config_.decel_lim_x = node->declare_parameter(plugin_name_ + ".decel_lim_x", -2.5);
  config_.decel_lim_y = node->declare_parameter(plugin_name_ + ".decel_lim_y", -2.5);
  config_.decel_lim_theta = node->declare_parameter(plugin_name_ + ".decel_lim_theta", -3.2);
  config_.goal_distance_bias = node->declare_parameter(plugin_name_ + ".goal_distance_bias", 32.0);
  config_.path_distance_bias = node->declare_parameter(plugin_name_ + ".path_distance_bias", 0.0);
  config_.obstacle_cost_bias = node->declare_parameter(plugin_name_ + ".obstacle_cost_bias", 0.01);
  config_.alignment_cost_bias = node->declare_parameter(plugin_name_ + ".alignment_cost_bias", 0.0);
  config_.rotation_stopped_vel = node->declare_parameter(plugin_name_ + ".rotation_stopped_vel", 0.1);
  config_.trans_stopped_vel = node->declare_parameter(plugin_name_ + ".trans_stopped_vel", 0.1);
  config_.use_dwa = node->declare_parameter(plugin_name_ + ".use_dwa", true);
  config_.robot_type = static_cast<RobotType>(
    node->declare_parameter(plugin_name_ + ".robot_type", 0));

  dist_threshold_ = node->declare_parameter(plugin_name_ + ".dist_threshold", 0.25);
  min_global_plan_complete_size_ = node->declare_parameter(plugin_name_ + ".min_global_plan_complete_size", 20);
  plan_timeout_ = rclcpp::Duration::from_seconds(
    node->declare_parameter(plugin_name_ + ".plan_timeout", 5.0));
}

void AdaptiveDWAController::configureDWAPlanner() {
  planner_ = std::make_shared<DWAPlanner>();

  DWAConfig dwa_config;
  dwa_config.sim_time = config_.sim_time;
  dwa_config.sim_granularity = config_.sim_granularity;
  dwa_config.vx_samples = config_.vx_samples;
  dwa_config.vth_samples = config_.vth_samples;
  dwa_config.max_vel_x = config_.max_vel_x;
  dwa_config.min_vel_x = config_.min_vel_x;
  dwa_config.max_vel_theta = config_.max_vel_theta;
  dwa_config.min_vel_theta = config_.min_vel_theta;
  dwa_config.acc_lim_x = config_.acc_lim_x;
  dwa_config.acc_lim_theta = config_.acc_lim_theta;
  dwa_config.goal_distance_bias = config_.goal_distance_bias;
  dwa_config.obstacle_cost_bias = config_.obstacle_cost_bias;
  dwa_config.path_distance_bias = config_.path_distance_bias;

  if (!planner_->configure(dwa_config)) {
    throw nav2_core::PlannerException("Failed to configure DWA planner");
  }

  planner_->activate();
}

void AdaptiveDWAController::setupSensorCallbacks() {
  auto node = node_.lock();

  std::string laser_topic = node->declare_parameter(plugin_name_ + ".laser_topic", std::string("scan"));
  laser_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    laser_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
      for (auto& adapter : sensor_adapters_) {
        adapter->processLaserScan(*msg);
      }
    });

  std::string pointcloud_topic = node->declare_parameter(plugin_name_ + ".pointcloud_topic", std::string("points"));
  pointcloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    pointcloud_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      for (auto& adapter : sensor_adapters_) {
        adapter->processPointCloud2(*msg);
      }
    });

  RCLCPP_INFO(logger_, "Sensor callbacks configured");
}

void AdaptiveDWAController::cleanup() {
  RCLCPP_INFO(logger_, "Cleaning up AdaptiveDWA Controller");
  if (planner_) {
    planner_->cleanup();
  }
  laser_sub_.reset();
  pointcloud_sub_.reset();
  image_sub_.reset();
  depth_sub_.reset();
}

void AdaptiveDWAController::activate() {
  RCLCPP_INFO(logger_, "Activating AdaptiveDWA Controller");
  if (planner_) {
    planner_->activate();
  }
}

void AdaptiveDWAController::deactivate() {
  RCLCPP_INFO(logger_, "Deactivating AdaptiveDWA Controller");
  if (planner_) {
    planner_->deactivate();
  }
}

geometry_msgs::msg::TwistStamped AdaptiveDWAController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker) {

  std::lock_guard<std::mutex> lock(global_plan_mutex_);

  if (!planner_) {
    throw nav2_core::PlannerException("DWA planner not initialized");
  }

  if (isGoalReached(pose, goal_checker)) {
    geometry_msgs::msg::TwistStamped cmd_stamped;
    cmd_stamped.header.stamp = node_.lock()->now();
    cmd_stamped.header.frame_id = costmap_ros_->getGlobalFrameID();
    cmd_stamped.twist.linear.x = 0.0;
    cmd_stamped.twist.linear.y = 0.0;
    cmd_stamped.twist.angular.z = 0.0;
    return cmd_stamped;
  }

  pruneGlobalPlan(pose);

  auto cmd_vel = planner_->computeVelocityCommands(pose, velocity, global_plan_, costmap_ros_);

  geometry_msgs::msg::TwistStamped cmd_stamped;
  cmd_stamped.header.stamp = node_.lock()->now();
  cmd_stamped.header.frame_id = costmap_ros_->getGlobalFrameID();
  cmd_stamped.twist = cmd_vel;

  return cmd_stamped;
}

void AdaptiveDWAController::setSpeedLimit(const double & speed_limit, const bool & percentage) {
  if (speed_limit_percentage_) {
    config_.max_vel_x = config_.max_vel_x * speed_limit / 100.0;
  } else {
    config_.max_vel_x = speed_limit;
  }
}

void AdaptiveDWAController::setPlan(const nav_msgs::msg::Path & path) {
  std::lock_guard<std::mutex> lock(global_plan_mutex_);
  global_plan_ = path;
  last_plan_time_ = node_.lock()->now();

  if (planner_) {
    std::vector<geometry_msgs::msg::PoseStamped> poses;
    for (const auto& pose : path.poses) {
      poses.push_back(pose);
    }
    planner_->setPlan(poses);
  }
}

bool AdaptiveDWAController::isGoalReached(const geometry_msgs::msg::PoseStamped & pose,
                                            nav2_core::GoalChecker * goal_checker) {
  if (!goal_checker || global_plan_.poses.empty()) {
    return false;
  }

  geometry_msgs::msg::PoseStamped goal_pose = global_plan_.poses.back();
  return goal_checker->isGoalReached(pose.pose, goal_pose.pose);
}

void AdaptiveDWAController::pruneGlobalPlan(const geometry_msgs::msg::PoseStamped & pose) {
  if (global_plan_.poses.empty()) {
    return;
  }

  double dist_threshold = dist_threshold_;
  auto closest_pose_iter = global_plan_.poses.begin();
  double closest_dist = std::numeric_limits<double>::max();

  for (auto pose_it = global_plan_.poses.begin(); pose_it != global_plan_.poses.end(); ++pose_it) {
    double dx = pose_it->pose.position.x - pose.pose.position.x;
    double dy = pose_it->pose.position.y - pose.pose.position.y;
    double dist = std::sqrt(dx * dx + dy * dy);

    if (dist < closest_dist) {
      closest_dist = dist;
      closest_pose_iter = pose_it;
    }
  }

  if (closest_dist < dist_threshold) {
    global_plan_.poses.erase(global_plan_.poses.begin(), closest_pose_iter);
  }
}

}
