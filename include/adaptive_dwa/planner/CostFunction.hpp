#pragma once

#include "TrajectorySampler.hpp"
#include <vector>

namespace adaptive_dwa {

struct CostParameters {
  double goal_weight;
  double obstacle_weight;
  double path_weight;
  double smooth_weight;
};

class CostFunction {
public:
  CostFunction();
  ~CostFunction() = default;

  void setParameters(const CostParameters& params);
  
  double computeCost(const Trajectory& traj,
                     const std::vector<double>& goal,
                     const std::vector<std::vector<double>>& obstacles,
                     const std::vector<std::vector<double>>& reference_path);

  double goalDistanceCost(const TrajectoryPoint& point, const std::vector<double>& goal);
  double obstacleCost(const Trajectory& traj, const std::vector<std::vector<double>>& obstacles);
  double pathDeviationCost(const Trajectory& traj, const std::vector<std::vector<double>>& path);
  double smoothnessCost(const Trajectory& traj);

private:
  CostParameters params_;
};

}
