#pragma once

#include <memory>

namespace adaptive_dwa {

enum class ComputeBackendType {
  CPU,
  GPU
};

class ComputeBackend {
public:
  ComputeBackend() = default;
  virtual ~ComputeBackend() = default;

  virtual ComputeBackendType type() const = 0;
  virtual bool initialize() = 0;
  virtual void cleanup() = 0;

  virtual std::vector<std::vector<double>> rolloutTrajectories(
    const std::vector<std::pair<double, double>>& velocities,
    const std::vector<double>& start_pose,
    double dt, double horizon) = 0;

};

}
