#include "PredictedObstacleLayer.hpp"
#include <nav2_costmap_2d/costmap_math.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(adaptive_dwa::PredictedObstacleLayer, nav2_costmap_2d::Layer)

namespace adaptive_dwa {

PredictedObstacleLayer::PredictedObstacleLayer()
  : Layer(), enabled_(true), inflation_radius_(0.3),
    prediction_horizon_(2.0), obstacle_cost_value_(254.0),
    lethal_cost_threshold_(200.0), free_cost_value_(0.0),
    clock_(RCL_ROS_TIME), prediction_timeout_(0.5) {
}

PredictedObstacleLayer::~PredictedObstacleLayer() {
}

void PredictedObstacleLayer::onInitialize() {
  auto node = node_.lock();
  logger_ = node->get_logger();

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("inflation_radius", rclcpp::ParameterValue(0.3));
  declareParameter("prediction_horizon", rclcpp::ParameterValue(2.0));
  declareParameter("obstacle_cost_value", rclcpp::ParameterValue(254.0));
  declareParameter("lethal_cost_threshold", rclcpp::ParameterValue(200.0));
  declareParameter("free_cost_value", rclcpp::ParameterValue(0.0));
  declareParameter("prediction_timeout", rclcpp::ParameterValue(0.5));

  node->get_parameter(name_ + "." + "enabled", enabled_);
  node->get_parameter(name_ + "." + "inflation_radius", inflation_radius_);
  node->get_parameter(name_ + "." + "prediction_horizon", prediction_horizon_);
  node->get_parameter(name_ + "." + "obstacle_cost_value", obstacle_cost_value_);
  node->get_parameter(name_ + "." + "lethal_cost_threshold", lethal_cost_threshold_);
  node->get_parameter(name_ + "." + "free_cost_value", free_cost_value_);
  node->get_parameter(name_ + "." + "prediction_timeout", prediction_timeout_);

  RCLCPP_INFO(logger_, "PredictedObstacleLayer initialized");
  RCLCPP_INFO(logger_, "  enabled: %s", enabled_ ? "true" : "false");
  RCLCPP_INFO(logger_, "  inflation_radius: %.2f", inflation_radius_);
  RCLCPP_INFO(logger_, "  prediction_horizon: %.2f", prediction_horizon_);
}

void PredictedObstacleLayer::activate() {
  RCLCPP_INFO(logger_, "Activating PredictedObstacleLayer");
  enabled_ = true;
}

void PredictedObstacleLayer::deactivate() {
  RCLCPP_INFO(logger_, "Deactivating PredictedObstacleLayer");
  enabled_ = false;
}

void PredictedObstacleLayer::reset() {
  clearPredictions();
}

void PredictedObstacleLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double* min_x, double* min_y, double* max_x, double* max_y) {

  if (!enabled_ || predictions_.empty()) {
    return;
  }

  processPredictions(clock_.now().seconds());

  std::lock_guard<std::mutex> lock(predictions_mutex_);

  for (const auto& pred : predictions_) {
    double px = pred.x + inflation_radius_;
    double py = pred.y + inflation_radius_;
    double mx = pred.x - inflation_radius_;
    double my = pred.y - inflation_radius_;

    *min_x = std::min(*min_x, mx);
    *min_y = std::min(*min_y, my);
    *max_x = std::max(*max_x, px);
    *max_y = std::max(*max_y, py);
  }
}

void PredictedObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D& master_grid,
  int min_i, int min_j, int max_i, int max_j) {

  if (!enabled_ || predictions_.empty()) {
    return;
  }

  std::lock_guard<std::mutex> lock(predictions_mutex_);

  for (const auto& pred : predictions_) {
    markObstacle(master_grid, pred.x, pred.y, pred.radius + inflation_radius_);
  }
}

void PredictedObstacleLayer::addPrediction(const ObstaclePrediction& prediction) {
  std::lock_guard<std::mutex> lock(predictions_mutex_);
  predictions_.push_back(prediction);
}

void PredictedObstacleLayer::clearPredictions() {
  std::lock_guard<std::mutex> lock(predictions_mutex_);
  predictions_.clear();
}

void PredictedObstacleLayer::setPredictor(std::shared_ptr<Predictor> predictor) {
  predictor_ = predictor;
}

void PredictedObstacleLayer::processPredictions(double current_time) {
  std::lock_guard<std::mutex> lock(predictions_mutex_);

  auto it = predictions_.begin();
  while (it != predictions_.end()) {
    double age = current_time - it->timestamp.seconds();

    if (age > prediction_timeout_) {
      it = predictions_.erase(it);
    } else {
      ++it;
    }
  }
}

void PredictedObstacleLayer::markObstacle(
  nav2_costmap_2d::Costmap2D& master_grid,
  double wx, double wy, double radius) {

  unsigned int mx, my;
  if (!master_grid.worldToMap(wx, wy, mx, my)) {
    return;
  }

  unsigned int size_x = master_grid.getSizeInCellsX();
  unsigned int size_y = master_grid.getSizeInCellsY();

  int radius_cells = static_cast<int>(std::ceil(radius / master_grid.getResolution()));

  for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      if (dx * dx + dy * dy > radius_cells * radius_cells) {
        continue;
      }

      int cell_x = static_cast<int>(mx) + dx;
      int cell_y = static_cast<int>(my) + dy;

      if (!isCellInBounds(cell_x, cell_y, size_x, size_y)) {
        continue;
      }

      unsigned char cost = master_grid.getCost(cell_x, cell_y);

      if (cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
          cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        continue;
      }

      unsigned char new_cost = static_cast<unsigned char>(obstacle_cost_value_);
      master_grid.setCost(cell_x, cell_y, new_cost);
    }
  }
}

bool PredictedObstacleLayer::isCellInBounds(int mx, int my, 
                                             unsigned int size_x, unsigned int size_y) {
  return mx >= 0 && static_cast<unsigned int>(mx) < size_x &&
         my >= 0 && static_cast<unsigned int>(my) < size_y;
}

}
