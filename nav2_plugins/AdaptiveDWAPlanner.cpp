#include "AdaptiveDWAPlanner.hpp"
#include <nav2_core/exceptions.hpp>
#include <nav2_util/geometry_utils.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <chrono>
#include <algorithm>
#include <queue>

PLUGINLIB_EXPORT_CLASS(adaptive_dwa::AdaptiveDWAPlanner, nav2_core::GlobalPlanner)

namespace adaptive_dwa {

AdaptiveDWAPlanner::AdaptiveDWAPlanner()
  : clock_(RCL_ROS_TIME) {
}

void AdaptiveDWAPlanner::configure(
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

  map_size_x_ = costmap_->getSizeInCellsX();
  map_size_y_ = costmap_->getSizeInCellsY();
  resolution_ = costmap_->getResolution();
  origin_x_ = costmap_->getOriginX();
  origin_y_ = costmap_->getOriginY();

  RCLCPP_INFO(logger_, "AdaptiveDWA Global Planner configured successfully");
}

void AdaptiveDWAPlanner::getParams() {
  auto node = node_.lock();

  config_.tolerance = node->declare_parameter(plugin_name_ + ".tolerance", 0.5);
  config_.max_planning_time = node->declare_parameter(plugin_name_ + ".max_planning_time", 5.0);
  config_.max_iterations = static_cast<int>(node->declare_parameter(plugin_name_ + ".max_iterations", 100000));
  config_.step_size = node->declare_parameter(plugin_name_ + ".step_size", resolution_);
  config_.min_dist_from_robot = node->declare_parameter(plugin_name_ + ".min_dist_from_robot", 0.5);
  config_.use_adaptive = node->declare_parameter(plugin_name_ + ".use_adaptive", true);
  config_.use_prediction = node->declare_parameter(plugin_name_ + ".use_prediction", true);
  config_.prediction_horizon = node->declare_parameter(plugin_name_ + ".prediction_horizon", 2.0);
  config_.use_gpu = node->declare_parameter(plugin_name_ + ".use_gpu", false);

  max_planning_time_ = rclcpp::Duration::from_seconds(config_.max_planning_time);
}

void AdaptiveDWAPlanner::cleanup() {
  RCLCPP_INFO(logger_, "Cleaning up AdaptiveDWA Global Planner");
}

void AdaptiveDWAPlanner::activate() {
  RCLCPP_INFO(logger_, "Activating AdaptiveDWA Global Planner");
}

void AdaptiveDWAPlanner::deactivate() {
  RCLCPP_INFO(logger_, "Deactivating AdaptiveDWA Global Planner");
}

nav_msgs::msg::Path AdaptiveDWAPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) {

  nav_msgs::msg::Path plan;

  if (!makePlan(start, goal, plan)) {
    throw nav2_core::PlannerException("Failed to create plan");
  }

  return plan;
}

bool AdaptiveDWAPlanner::makePlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  nav_msgs::msg::Path & plan) {

  plan.header = start.header;
  plan.poses.clear();

  if (!isValid(start.pose.position)) {
    RCLCPP_WARN(logger_, "Start pose is outside map bounds");
    return false;
  }

  if (!isValid(goal.pose.position)) {
    RCLCPP_WARN(logger_, "Goal pose is outside map bounds");
    return false;
  }

  auto start_time = clock_.now();

  std::vector<geometry_msgs::msg::PoseStamped> path;
  path.push_back(start);

  geometry_msgs::msg::PoseStamped current = start;

  double total_distance = 0.0;
  int iterations = 0;

  while (iterations < config_.max_iterations) {
    auto current_time = clock_.now();
    if ((current_time - start_time) > max_planning_time_) {
      RCLCPP_WARN(logger_, "Planning timeout reached");
      break;
    }

    double dx = goal.pose.position.x - current.pose.position.x;
    double dy = goal.pose.position.y - current.pose.position.y;
    double dist_to_goal = std::sqrt(dx * dx + dy * dy);

    if (dist_to_goal < config_.tolerance) {
      path.push_back(goal);
      break;
    }

    geometry_msgs::msg::Point best_next;
    double best_cost = std::numeric_limits<double>::max();

    std::vector<geometry_msgs::msg::Point> neighbors;
    getNeighbors(current.pose.position, neighbors);

    for (const auto& neighbor : neighbors) {
      if (!isValid(neighbor)) {
        continue;
      }

      unsigned int mx, my;
      if (!costmap_->worldToMap(neighbor.x, neighbor.y, mx, my)) {
        continue;
      }

      unsigned char cost = costmap_->getCost(mx, my);
      if (cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
          cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        continue;
      }

      double neighbor_dx = goal.pose.position.x - neighbor.x;
      double neighbor_dy = goal.pose.position.y - neighbor.y;
      double neighbor_dist = std::sqrt(neighbor_dx * neighbor_dx + neighbor_dy * neighbor_dy);

      double cost_estimate = total_distance + config_.step_size + neighbor_dist + cost * 0.01;

      if (cost_estimate < best_cost) {
        best_cost = cost_estimate;
        best_next = neighbor;
      }
    }

    if (best_cost == std::numeric_limits<double>::max()) {
      RCLCPP_WARN(logger_, "No valid neighbors found at iteration %d", iterations);
      break;
    }

    geometry_msgs::msg::PoseStamped next_pose;
    next_pose.header = current.header;
    next_pose.pose.position = best_next;
    next_pose.pose.position.z = 0.0;

    double yaw = std::atan2(dy, dx);
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    next_pose.pose.orientation = tf2::toMsg(q);

    path.push_back(next_pose);
    current = next_pose;
    total_distance += config_.step_size;

    iterations++;
  }

  if (path.size() < 2) {
    RCLCPP_WARN(logger_, "Failed to find valid path");
    return false;
  }

  plan.poses = path;
  simplifyPath(plan);
  smoothPath(plan);

  RCLCPP_INFO(logger_, "Planning completed with %d poses in %d iterations", 
              static_cast<int>(plan.poses.size()), iterations);

  return true;
}

void AdaptiveDWAPlanner::simplifyPath(nav_msgs::msg::Path & plan) {
  if (plan.poses.size() < 3) return;

  nav_msgs::msg::Path simplified;
  simplified.header = plan.header;
  simplified.poses.push_back(plan.poses[0]);

  for (size_t i = 1; i < plan.poses.size() - 1; ++i) {
    const auto& prev = simplified.poses.back().pose.position;
    const auto& curr = plan.poses[i].pose.position;
    const auto& next = plan.poses[i + 1].pose.position;

    double dx1 = curr.x - prev.x;
    double dy1 = curr.y - prev.y;
    double dx2 = next.x - curr.x;
    double dy2 = next.y - curr.y;

    double angle_diff = std::abs(std::atan2(dx1 * dy2 - dy1 * dx2, dx1 * dx2 + dy1 * dy2));

    if (angle_diff > 0.1) {
      simplified.poses.push_back(plan.poses[i]);
    }
  }

  simplified.poses.push_back(plan.poses.back());
  plan.poses = simplified.poses;
}

void AdaptiveDWAPlanner::smoothPath(nav_msgs::msg::Path & plan) {
  if (plan.poses.size() < 3) return;

  const int iterations = 5;
  const double weight_data = 0.5;
  const double weight_smooth = 0.3;

  std::vector<geometry_msgs::msg::Point> points;
  for (const auto& pose : plan.poses) {
    points.push_back(pose.pose.position);
  }

  for (int iter = 0; iter < iterations; ++iter) {
    for (size_t i = 1; i < points.size() - 1; ++i) {
      geometry_msgs::msg::Point prev = points[i - 1];
      geometry_msgs::msg::Point curr = points[i];
      geometry_msgs::msg::Point next = points[i + 1];

      points[i].x += weight_data * (curr.x - points[i].x) + 
                     weight_smooth * (prev.x + next.x - 2 * points[i].x);
      points[i].y += weight_data * (curr.y - points[i].y) + 
                     weight_smooth * (prev.y + next.y - 2 * points[i].y);
    }
  }

  for (size_t i = 0; i < plan.poses.size(); ++i) {
    plan.poses[i].pose.position = points[i];
  }
}

bool AdaptiveDWAPlanner::isValid(const geometry_msgs::msg::Point & point) {
  unsigned int mx, my;
  return costmap_->worldToMap(point.x, point.y, mx, my);
}

void AdaptiveDWAPlanner::getNeighbors(
  const geometry_msgs::msg::Point & current,
  std::vector<geometry_msgs::msg::Point> & neighbors) {

  neighbors.clear();
  neighbors.reserve(8);

  const double step = config_.step_size;

  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      if (dx == 0 && dy == 0) continue;

      geometry_msgs::msg::Point neighbor;
      neighbor.x = current.x + dx * step;
      neighbor.y = current.y + dy * step;
      neighbor.z = 0.0;
      neighbors.push_back(neighbor);
    }
  }
}

}
