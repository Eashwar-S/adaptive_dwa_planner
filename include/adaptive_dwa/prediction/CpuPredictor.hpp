#pragma once

#include "Predictor.hpp"
#include <vector>
#include <memory>

namespace adaptive_dwa {

class CpuPredictor : public Predictor {
public:
  CpuPredictor();
  ~CpuPredictor() = default;

  bool initialize() override;
  void cleanup() override;

  std::vector<std::vector<double>> predictObstacles(
    const std::vector<std::vector<double>>& current_obstacles,
    double dt, double horizon) override;

  void setVelocityModel(double max_vel, double max_acc) override;

private:
  std::vector<double> predictSingleObstacle(
    const std::vector<double>& obstacle,
    double dt, double horizon);

  bool initialized_;
};

}
