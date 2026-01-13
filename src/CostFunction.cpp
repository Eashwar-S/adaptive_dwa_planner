#include "adaptive_dwa/planner/CostFunction.hpp"
#include <cmath>
#include <algorithm>

namespace adaptive_dwa {

CostFunction::CostFunction() {
  params_.goal_weight = 1.0;
  params_.obstacle_weight = 10.0;
  params_.path_weight = 1.0;
  params_.smooth_weight = 0.1;
}

void CostFunction::setParameters(const CostParameters& params) {
  params_ = params;
}

double CostFunction::computeCost(const Trajectory& traj, const std::vector<double>& goal,
                                  const std::vector<std::vector<double>>& obstacles,
                                  const std::vector<std::vector<double>>& reference_path) {
  if (traj.points.empty()) {
    return std::numeric_limits<double>::max();
  }

  double goal_cost = 0.0;
  if (goal.size() >= 2) {
    goal_cost = goalDistanceCost(traj.points.back(), goal);
  }

  double obs_cost = obstacleCost(traj, obstacles);
  double path_cost = pathDeviationCost(traj, reference_path);
  double smooth_cost = smoothnessCost(traj);

  return params_.goal_weight * goal_cost +
         params_.obstacle_weight * obs_cost +
         params_.path_weight * path_cost +
         params_.smooth_weight * smooth_cost;
}

double CostFunction::goalDistanceCost(const TrajectoryPoint& point, const std::vector<double>& goal) {
  if (goal.size() < 2) return 0.0;
  double dx = point.x - goal[0];
  double dy = point.y - goal[1];
  return std::sqrt(dx * dx + dy * dy);
}

double CostFunction::obstacleCost(const Trajectory& traj, const std::vector<std::vector<double>>& obstacles) {
  double min_dist = std::numeric_limits<double>::max();

  for (const auto& point : traj.points) {
    for (const auto& obs : obstacles) {
      if (obs.size() < 2) continue;
      double dx = point.x - obs[0];
      double dy = point.y - obs[1];
      double dist = std::sqrt(dx * dx + dy * dy);
      min_dist = std::min(min_dist, dist);
    }
  }

  const double robot_radius = 0.3;
  if (min_dist < robot_radius) {
    return std::numeric_limits<double>::max();
  }

  return 1.0 / (min_dist - robot_radius + 0.001);
}

double CostFunction::pathDeviationCost(const Trajectory& traj, const std::vector<std::vector<double>>& path) {
  if (path.empty()) return 0.0;

  double total_dist = 0.0;
  int count = 0;

  for (const auto& point : traj.points) {
    double min_dist = std::numeric_limits<double>::max();
    for (const auto& path_point : path) {
      if (path_point.size() < 2) continue;
      double dx = point.x - path_point[0];
      double dy = point.y - path_point[1];
      double dist = std::sqrt(dx * dx + dy * dy);
      min_dist = std::min(min_dist, dist);
    }
    total_dist += min_dist;
    count++;
  }

  return count > 0 ? total_dist / count : 0.0;
}

double CostFunction::smoothnessCost(const Trajectory& traj) {
  if (traj.points.size() < 2) return 0.0;

  double acc_sum = 0.0;
  for (size_t i = 1; i < traj.points.size(); ++i) {
    double dt = traj.points[i].time - traj.points[i-1].time;
    if (dt > 0.0001) {
      double dv = traj.vx;
      double dw = traj.vw;
      acc_sum += std::abs(dv) + std::abs(dw);
    }
  }

  return acc_sum / traj.points.size();
}

}
