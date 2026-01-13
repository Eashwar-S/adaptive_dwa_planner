#include "adaptive_dwa/planner/TrajectorySampler.hpp"
#include <algorithm>

namespace adaptive_dwa {

TrajectorySampler::TrajectorySampler()
  : v_min_(0.0), v_max_(0.5), w_min_(-1.0), w_max_(1.0),
    v_samples_(20), w_samples_(20) {
}

void TrajectorySampler::setVelWindow(double v_min, double v_max, double w_min, double w_max) {
  v_min_ = v_min;
  v_max_ = v_max;
  w_min_ = w_min;
  w_max_ = w_max;
}

void TrajectorySampler::setResolution(int v_samples, int w_samples) {
  v_samples_ = v_samples;
  w_samples_ = w_samples;
}

std::vector<std::pair<double, double>> TrajectorySampler::sampleVelocities() {
  std::vector<std::pair<double, double>> velocities;
  
  double dv = v_samples_ > 1 ? (v_max_ - v_min_) / (v_samples_ - 1) : 0.0;
  double dw = w_samples_ > 1 ? (w_max_ - w_min_) / (w_samples_ - 1) : 0.0;
  
  for (int i = 0; i < v_samples_; ++i) {
    double v = v_min_ + i * dv;
    for (int j = 0; j < w_samples_; ++j) {
      double w = w_min_ + j * dw;
      velocities.push_back({v, w});
    }
  }
  
  return velocities;
}

}
