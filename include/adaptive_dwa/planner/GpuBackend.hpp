#pragma once

#ifdef CUDA_FOUND
#include "ComputeBackend.hpp"
#include <vector>
#include <memory>

namespace adaptive_dwa {

class GpuBackend : public ComputeBackend {
public:
  GpuBackend();
  ~GpuBackend() = default;

  ComputeBackendType type() const override { return ComputeBackendType::GPU; }
  bool initialize() override;
  void cleanup() override;

  std::vector<std::vector<double>> rolloutTrajectories(
    const std::vector<std::pair<double, double>>& velocities,
    const std::vector<double>& start_pose,
    double dt, double horizon) override;

private:
  bool initialized_;
  int gpu_device_id_;
};

}

#else
namespace adaptive_dwa {

class GpuBackend : public ComputeBackend {
public:
  GpuBackend() = default;
  ~GpuBackend() = default;

  ComputeBackendType type() const override { return ComputeBackendType::GPU; }
  bool initialize() override { return false; }
  void cleanup() override {}

  std::vector<std::vector<double>> rolloutTrajectories(
    const std::vector<std::pair<double, double>>&,
    const std::vector<double>&,
    double, double) override { return {}; }
};

}
#endif
