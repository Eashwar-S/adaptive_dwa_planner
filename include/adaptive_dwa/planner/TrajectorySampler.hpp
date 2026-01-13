#pragma once

#include <memory>
#include <vector>
#include <tuple>
#include "ComputeBackend.hpp"

namespace adaptive_dwa {

struct TrajectoryPoint {
  double x;
  double y;
  double theta;
  double time;
};

struct Trajectory {
  std::vector<TrajectoryPoint> points;
  double vx;
  double vw;
  double cost;
};

class TrajectorySampler {
public:
  TrajectorySampler();
  ~TrajectorySampler() = default;

  void setVelWindow(double v_min, double v_max, double w_min, double w_max);
  void setResolution(int v_samples, int w_samples);
  
  std::vector<std::pair<double, double>> sampleVelocities();

private:
  double v_min_, v_max_;
  double w_min_, w_max_;
  int v_samples_, w_samples_;
};

}
