#pragma once

#include "adaptive_dwa/prediction/Predictor.hpp"
#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <memory>
#include <vector>
#include <mutex>

namespace adaptive_dwa {

struct ObstaclePrediction {
  double x;
  double y;
  double vx;
  double vy;
  double radius;
  rclcpp::Time timestamp;
};

class PredictedObstacleLayer : public nav2_costmap_2d::Layer {
public:
  PredictedObstacleLayer();
  ~PredictedObstacleLayer() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double* min_x,
    double* min_y, double* max_x, double* max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D& master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

  void addPrediction(const ObstaclePrediction& prediction);
  void clearPredictions();

  void setPredictor(std::shared_ptr<Predictor> predictor);

private:
  void processPredictions(double current_time);
  void raytraceFreeSpace(
    nav2_costmap_2d::Costmap2D& master_grid,
    double ox, double oy, double range_x, double range_y);
  void markObstacle(
    nav2_costmap_2d::Costmap2D& master_grid,
    double wx, double wy, double radius);
  bool isCellInBounds(int mx, int my, unsigned int size_x, unsigned int size_y);

  std::shared_ptr<Predictor> predictor_;
  std::vector<ObstaclePrediction> predictions_;
  std::mutex predictions_mutex_;

  bool enabled_;
  double inflation_radius_;
  double prediction_horizon_;
  double obstacle_cost_value_;
  double lethal_cost_threshold_;
  double free_cost_value_;

  rclcpp::Clock clock_;
  rclcpp::Time last_prediction_time_;
  double prediction_timeout_;
};

}
