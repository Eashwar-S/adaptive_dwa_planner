#include "adaptive_dwa/prediction/CpuPredictor.hpp"
#include <cmath>
#include <algorithm>

namespace adaptive_dwa {

CpuPredictor::CpuPredictor()
  : Predictor(), initialized_(false) {
  max_vel_ = 1.0;
  max_acc_ = 0.5;
}

bool CpuPredictor::initialize() {
  initialized_ = true;
  return true;
}

void CpuPredictor::cleanup() {
  initialized_ = false;
}

std::vector<std::vector<double>> CpuPredictor::predictObstacles(
  const std::vector<std::vector<double>>& current_obstacles,
  double dt, double horizon) {

  std::vector<std::vector<double>> predictions;

  for (const auto& obstacle : current_obstacles) {
    auto pred = predictSingleObstacle(obstacle, dt, horizon);
    if (!pred.empty()) {
      predictions.push_back(pred);
    }
  }

  return predictions;
}

std::vector<double> CpuPredictor::predictSingleObstacle(
  const std::vector<double>& obstacle, double dt, double horizon) {

  if (obstacle.size() < 2) return {};

  std::vector<double> prediction;
  int num_steps = static_cast<int>(horizon / dt) + 1;
  prediction.reserve(num_steps * 2);

  double x = obstacle[0];
  double y = obstacle[1];
  double vx = obstacle.size() > 2 ? obstacle[2] : 0.0;
  double vy = obstacle.size() > 3 ? obstacle[3] : 0.0;

  for (int i = 0; i < num_steps; ++i) {
    prediction.push_back(x);
    prediction.push_back(y);
    prediction.push_back(vx);
    prediction.push_back(vy);

    x += vx * dt;
    y += vy * dt;

    double speed = std::sqrt(vx * vx + vy * vy);
    if (speed > max_vel_) {
      vx *= max_vel_ / speed;
      vy *= max_vel_ / speed;
    }
  }

  return prediction;
}

void CpuPredictor::setVelocityModel(double max_vel, double max_acc) {
  max_vel_ = max_vel;
  max_acc_ = max_acc;
}

}
