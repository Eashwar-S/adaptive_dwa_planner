#pragma once

#include "ComputeBackend.hpp"
#include "TrajectorySampler.hpp"
#include <vector>
#include <memory>
#include <omp.h>

namespace adaptive_dwa {

class CpuBackend : public ComputeBackend {
public:
  CpuBackend();
  ~CpuBackend() = default;

  ComputeBackendType type() const override { return ComputeBackendType::CPU; }
  bool initialize() override;
  void cleanup() override;

  std::vector<std::vector<double>> rolloutTrajectories(
    const std::vector<std::pair<double, double>>& velocities,
    const std::vector<double>& start_pose,
    double dt, double horizon) override;

  Trajectory rolloutSingleTrajectory(double vx, double vw, 
                                     const TrajectoryPoint& start,
                                     double dt, double horizon);

  void setNumThreads(int threads);

private:
  int num_threads_;
  bool initialized_;
};

}
