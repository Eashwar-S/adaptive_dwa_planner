#include "adaptive_dwa/planner/TrajectoryEvaluator.hpp"
#include <algorithm>
#include <limits>

namespace adaptive_dwa {

TrajectoryEvaluator::TrajectoryEvaluator() {
}

void TrajectoryEvaluator::setCostFunction(std::shared_ptr<CostFunction> cost_fn) {
  cost_fn_ = cost_fn;
}

void TrajectoryEvaluator::setBackend(std::shared_ptr<ComputeBackend> backend) {
  backend_ = backend;
}

Trajectory TrajectoryEvaluator::evaluateTrajectory(double vx, double vw, const TrajectoryPoint& start,
                                                     double dt, double horizon) {
  Trajectory traj;
  traj.vx = vx;
  traj.vw = vw;
  traj.cost = 0.0;

  if (!backend_) {
    return traj;
  }

  std::vector<double> start_pose = {start.x, start.y, start.theta};
  std::vector<std::pair<double, double>> velocities = {{vx, vw}};
  
  auto trajectories_data = backend_->rolloutTrajectories(velocities, start_pose, dt, horizon);
  
  if (!trajectories_data.empty() && !trajectories_data[0].empty()) {
    int num_points = trajectories_data[0].size() / 3;
    for (int i = 0; i < num_points; ++i) {
      TrajectoryPoint p;
      p.x = trajectories_data[0][i * 3 + 0];
      p.y = trajectories_data[0][i * 3 + 1];
      p.theta = trajectories_data[0][i * 3 + 2];
      p.time = i * dt;
      traj.points.push_back(p);
    }
  }

  return traj;
}

std::vector<Trajectory> TrajectoryEvaluator::evaluateVelocities(
  const std::vector<std::pair<double, double>>& velocities,
  const TrajectoryPoint& start, double dt, double horizon,
  const std::vector<std::vector<double>>& obstacle_predictions) {

  std::vector<Trajectory> trajectories;

  if (!backend_) {
    return trajectories;
  }

  std::vector<double> start_pose = {start.x, start.y, start.theta};
  auto trajectories_data = backend_->rolloutTrajectories(velocities, start_pose, dt, horizon);

  for (size_t i = 0; i < velocities.size() && i < trajectories_data.size(); ++i) {
    Trajectory traj;
    traj.vx = velocities[i].first;
    traj.vw = velocities[i].second;
    traj.cost = 0.0;

    if (!trajectories_data[i].empty()) {
      int num_points = trajectories_data[i].size() / 3;
      for (int j = 0; j < num_points; ++j) {
        TrajectoryPoint p;
        p.x = trajectories_data[i][j * 3 + 0];
        p.y = trajectories_data[i][j * 3 + 1];
        p.theta = trajectories_data[i][j * 3 + 2];
        p.time = j * dt;
        traj.points.push_back(p);
      }
    }
    trajectories.push_back(traj);
  }

  return trajectories;
}

Trajectory TrajectoryEvaluator::selectBestTrajectory(const std::vector<Trajectory>& trajectories) {
  if (trajectories.empty()) {
    Trajectory empty;
    empty.vx = 0.0;
    empty.vw = 0.0;
    empty.cost = std::numeric_limits<double>::max();
    return empty;
  }

  auto best_it = std::min_element(trajectories.begin(), trajectories.end(),
    [](const Trajectory& a, const Trajectory& b) { return a.cost < b.cost; });

  return *best_it;
}

}
