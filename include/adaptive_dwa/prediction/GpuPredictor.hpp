#pragma once

#ifdef CUDA_FOUND
#include "Predictor.hpp"
#include <vector>
#include <memory>

namespace adaptive_dwa {

class GpuPredictor : public Predictor {
public:
  GpuPredictor();
  ~GpuPredictor() = default;

  bool initialize() override;
  void cleanup() override;

  std::vector<std::vector<double>> predictObstacles(
    const std::vector<std::vector<double>>& current_obstacles,
    double dt, double horizon) override;

  void setVelocityModel(double max_vel, double max_acc) override;

private:
  bool initialized_;
};

}

#else
namespace adaptive_dwa {

class GpuPredictor : public Predictor {
public:
  GpuPredictor() = default;
  ~GpuPredictor() = default;

  bool initialize() override { return false; }
  void cleanup() override {}

  std::vector<std::vector<double>> predictObstacles(
    const std::vector<std::vector<double>>&,
    double, double) override { return {}; }

  void setVelocityModel(double, double) override {}
};

}
#endif
