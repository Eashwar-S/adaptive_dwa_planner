#pragma once

#include "TrajectorySampler.hpp"
#include "CostFunction.hpp"
#include "HardwareManager.hpp"
#include <memory>

namespace adaptive_dwa {

class TrajectoryEvaluator {
public:
  TrajectoryEvaluator();
  ~TrajectoryEvaluator() = default;

  void setCostFunction(std::shared_ptr<CostFunction> cost_fn);
  void setBackend(std::shared_ptr<ComputeBackend> backend);
  
  Trajectory evaluateTrajectory(double vx, double vw, const TrajectoryPoint& start, 
                                double dt, double horizon);

  std::vector<Trajectory> evaluateVelocities(const std::vector<std::pair<double, double>>& velocities,
                                             const TrajectoryPoint& start,
                                             double dt, double horizon,
                                             const std::vector<std::vector<double>>& obstacle_predictions);

  Trajectory selectBestTrajectory(const std::vector<Trajectory>& trajectories);

private:
  std::shared_ptr<CostFunction> cost_fn_;
  std::shared_ptr<ComputeBackend> backend_;
};

}
