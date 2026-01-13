#include "adaptive_dwa/planner/DWAPlanner.hpp"
#include <cmath>
#include <algorithm>

namespace adaptive_dwa {

DWAPlanner::DWAPlanner()
  : configured_(false), active_(false), current_vx_(0.0), current_vw_(0.0),
    window_vx_min_(0.0), window_vx_max_(0.0), window_vw_min_(0.0), window_vw_max_(0.0) {
  hardware_manager_ = std::make_shared<HardwareManager>();
  sampler_ = std::make_shared<TrajectorySampler>();
  evaluator_ = std::make_shared<TrajectoryEvaluator>();
  cost_fn_ = std::make_shared<CostFunction>();
}

DWAPlanner::~DWAPlanner() {
  cleanup();
}

bool DWAPlanner::configure(const DWAConfig& config) {
  config_ = config;

  if (!hardware_manager_->initialize()) {
    return false;
  }

  initializeBackends();

  sampler_->setResolution(config.vx_samples, config.vth_samples);
  sampler_->setVelWindow(config.min_vel_x, config.max_vel_x, 
                         config.min_vel_theta, config.max_vel_theta);

  CostParameters cost_params;
  cost_params.goal_weight = config.goal_distance_bias;
  cost_params.obstacle_weight = config.obstacle_cost_bias;
  cost_params.path_weight = config.path_distance_bias;
  cost_params.smooth_weight = 0.1;
  cost_fn_->setParameters(cost_params);

  evaluator_->setCostFunction(cost_fn_);

  configured_ = true;
  return true;
}

void DWAPlanner::initializeBackends() {
  auto backend_type = hardware_manager_->getPreferredBackend();

  if (backend_type == ComputeBackendType::GPU) {
    backend_ = std::make_shared<GpuBackend>();
    predictor_ = std::make_shared<GpuPredictor>();
  } else {
    backend_ = std::make_shared<CpuBackend>();
    predictor_ = std::make_shared<CpuPredictor>();
  }

  backend_->initialize();
  predictor_->initialize();
  evaluator_->setBackend(backend_);
}

bool DWAPlanner::activate() {
  if (!configured_) {
    return false;
  }
  active_ = true;
  return true;
}

bool DWAPlanner::deactivate() {
  active_ = false;
  return true;
}

bool DWAPlanner::cleanup() {
  if (backend_) backend_->cleanup();
  if (predictor_) predictor_->cleanup();
  hardware_manager_->cleanup();
  active_ = false;
  configured_ = false;
  return true;
}

void DWAPlanner::setPlan(const std::vector<geometry_msgs::msg::PoseStamped>& plan) {
  global_plan_ = plan;
}

geometry_msgs::msg::Twist DWAPlanner::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped& current_pose,
  const geometry_msgs::msg::Twist& current_vel,
  const std::vector<geometry_msgs::msg::PoseStamped>& global_plan,
  nav2_costmap_2d::Costmap2DROS* costmap) {

  if (!active_ || !configured_) {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;
    return cmd;
  }

  global_plan_ = global_plan;
  current_vx_ = current_vel.linear.x;
  current_vw_ = current_vel.angular.z;

  updateDynamicWindow(current_vel);

  std::vector<std::pair<double, double>> velocities = sampler_->sampleVelocities();

  TrajectoryPoint start = poseToTrajectoryPoint(current_pose);

  std::vector<std::vector<double>> obstacles;
  if (costmap && costmap->getCostmap()) {
    auto costmap_ptr = costmap->getCostmap();
    for (unsigned int i = 0; i < costmap_ptr->getSizeInCellsX(); i += 4) {
      for (unsigned int j = 0; j < costmap_ptr->getSizeInCellsY(); j += 4) {
        if (costmap_ptr->getCost(i, j) >= 100) {
          double wx, wy;
          costmap_ptr->mapToWorld(i, j, wx, wy);
          obstacles.push_back({wx, wy, 0.0, 0.0});
        }
      }
    }
  }

  auto predicted_obstacles = predictor_->predictObstacles(obstacles, config_.sim_granularity, config_.sim_time);

  std::vector<Trajectory> trajectories;
  for (const auto& vel : velocities) {
    Trajectory traj = evaluator_->evaluateTrajectory(vel.first, vel.second, start, 
                                                      config_.sim_granularity, config_.sim_time);
    trajectories.push_back(traj);
  }

  std::vector<double> goal;
  if (!global_plan_.empty()) {
    auto last_pose = global_plan_.back();
    goal = {last_pose.pose.position.x, last_pose.pose.position.y};
  }

  std::vector<std::vector<double>> ref_path;
  for (const auto& pose : global_plan_) {
    ref_path.push_back({pose.pose.position.x, pose.pose.position.y});
  }

  for (auto& traj : trajectories) {
    traj.cost = cost_fn_->computeCost(traj, goal, predicted_obstacles, ref_path);
  }

  Trajectory best_traj = evaluator_->selectBestTrajectory(trajectories);

  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = best_traj.vx;
  cmd.angular.z = best_traj.vw;
  return cmd;
}

void DWAPlanner::updateDynamicWindow(const geometry_msgs::msg::Twist& current_vel) {
  window_vx_min_ = std::max(config_.min_vel_x, current_vel.linear.x - config_.acc_lim_x * config_.sim_time);
  window_vx_max_ = std::min(config_.max_vel_x, current_vel.linear.x + config_.acc_lim_x * config_.sim_time);
  window_vw_min_ = std::max(config_.min_vel_theta, current_vel.angular.z - config_.acc_lim_theta * config_.sim_time);
  window_vw_max_ = std::min(config_.max_vel_theta, current_vel.angular.z + config_.acc_lim_theta * config_.sim_time);

  sampler_->setVelWindow(window_vx_min_, window_vx_max_, window_vw_min_, window_vw_max_);
}

TrajectoryPoint DWAPlanner::poseToTrajectoryPoint(const geometry_msgs::msg::PoseStamped& pose) {
  TrajectoryPoint point;
  point.x = pose.pose.position.x;
  point.y = pose.pose.position.y;
  
  tf2::Quaternion q(
    pose.pose.orientation.x,
    pose.pose.orientation.y,
    pose.pose.orientation.z,
    pose.pose.orientation.w);
  tf2::Matrix3x3 m(q);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);
  point.theta = yaw;
  point.time = 0.0;
  
  return point;
}

}
