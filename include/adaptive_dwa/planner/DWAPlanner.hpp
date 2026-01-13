#pragma once

#include "TrajectorySampler.hpp"
#include "TrajectoryEvaluator.hpp"
#include "CostFunction.hpp"
#include "HardwareManager.hpp"
#include "CpuBackend.hpp"
#include "GpuBackend.hpp"
#include "prediction/Predictor.hpp"
#include "prediction/CpuPredictor.hpp"
#include "prediction/GpuPredictor.hpp"
#include <memory>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

namespace adaptive_dwa {

struct DWAConfig {
  double sim_time;
  double sim_granularity;
  double vx_samples;
  double vth_samples;
  double max_vel_x;
  double min_vel_x;
  double max_vel_theta;
  double min_vel_theta;
  double acc_lim_x;
  double acc_lim_theta;
  double goal_distance_bias;
  double obstacle_cost_bias;
  double path_distance_bias;
};

class DWAPlanner {
public:
  DWAPlanner();
  ~DWAPlanner();

  bool configure(const DWAConfig& config);
  bool activate();
  bool deactivate();
  bool cleanup();

  geometry_msgs::msg::Twist computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped& current_pose,
    const geometry_msgs::msg::Twist& current_vel,
    const std::vector<geometry_msgs::msg::PoseStamped>& global_plan,
    nav2_costmap_2d::Costmap2DROS* costmap);

  void setPlan(const std::vector<geometry_msgs::msg::PoseStamped>& plan);

private:
  void initializeBackends();
  void updateDynamicWindow(const geometry_msgs::msg::Twist& current_vel);
  TrajectoryPoint poseToTrajectoryPoint(const geometry_msgs::msg::PoseStamped& pose);

  std::shared_ptr<HardwareManager> hardware_manager_;
  std::shared_ptr<ComputeBackend> backend_;
  std::shared_ptr<Predictor> predictor_;
  std::shared_ptr<TrajectorySampler> sampler_;
  std::shared_ptr<TrajectoryEvaluator> evaluator_;
  std::shared_ptr<CostFunction> cost_fn_;

  DWAConfig config_;
  std::vector<geometry_msgs::msg::PoseStamped> global_plan_;
  
  double current_vx_, current_vw_;
  double window_vx_min_, window_vx_max_;
  double window_vw_min_, window_vw_max_;
  
  bool configured_;
  bool active_;
};

}
