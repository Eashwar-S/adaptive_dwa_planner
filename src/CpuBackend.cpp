#include "adaptive_dwa/planner/CpuBackend.hpp"
#include <cmath>
#include <algorithm>

namespace adaptive_dwa {

CpuBackend::CpuBackend()
  : num_threads_(4), initialized_(false) {
}

bool CpuBackend::initialize() {
  num_threads_ = omp_get_max_threads();
  initialized_ = true;
  return true;
}

void CpuBackend::cleanup() {
  initialized_ = false;
}

std::vector<std::vector<double>> CpuBackend::rolloutTrajectories(
  const std::vector<std::pair<double, double>>& velocities,
  const std::vector<double>& start_pose,
  double dt, double horizon) {

  std::vector<std::vector<double>> trajectories;
  if (velocities.empty() || start_pose.size() < 3) {
    return trajectories;
  }

  int num_steps = static_cast<int>(horizon / dt) + 1;

  #pragma omp parallel for
  for (size_t i = 0; i < velocities.size(); ++i) {
    Trajectory traj = rolloutSingleTrajectory(velocities[i].first, velocities[i].second,
                                               {start_pose[0], start_pose[1], start_pose[2], 0.0}, dt, horizon);
    std::vector<double> flat_traj;
    flat_traj.reserve(traj.points.size() * 3);
    for (const auto& p : traj.points) {
      flat_traj.push_back(p.x);
      flat_traj.push_back(p.y);
      flat_traj.push_back(p.theta);
    }

    #pragma omp critical
    {
      trajectories.push_back(flat_traj);
    }
  }

  return trajectories;
}

Trajectory CpuBackend::rolloutSingleTrajectory(double vx, double vw, const TrajectoryPoint& start,
                                                 double dt, double horizon) {
  Trajectory traj;
  traj.vx = vx;
  traj.vw = vw;

  int num_steps = static_cast<int>(horizon / dt) + 1;
  traj.points.reserve(num_steps);

  double x = start.x;
  double y = start.y;
  double theta = start.theta;

  for (int i = 0; i < num_steps; ++i) {
    TrajectoryPoint p;
    p.x = x;
    p.y = y;
    p.theta = theta;
    p.time = i * dt;
    traj.points.push_back(p);

    if (std::abs(vw) < 0.001) {
      x += vx * dt * std::cos(theta);
      y += vx * dt * std::sin(theta);
    } else {
      x += (vx / vw) * (std::sin(theta + vw * dt) - std::sin(theta));
      y += (vx / vw) * (std::cos(theta) - std::cos(theta + vw * dt));
      theta += vw * dt;
    }
  }

  return traj;
}

void CpuBackend::setNumThreads(int threads) {
  num_threads_ = std::max(1, threads);
}

}
