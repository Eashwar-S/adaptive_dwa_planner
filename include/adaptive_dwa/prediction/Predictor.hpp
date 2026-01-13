#pragma once

#include <vector>

namespace adaptive_dwa {

class Predictor {
public:
  Predictor() = default;
  virtual ~Predictor() = default;

  virtual bool initialize() = 0;
  virtual void cleanup() = 0;

  virtual std::vector<std::vector<double>> predictObstacles(
    const std::vector<std::vector<double>>& current_obstacles,
    double dt, double horizon) = 0;

  virtual void setVelocityModel(double max_vel, double max_acc) = 0;

protected:
  double max_vel_;
  double max_acc_;
};

}
