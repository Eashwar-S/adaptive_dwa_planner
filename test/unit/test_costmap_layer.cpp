#include <gtest/gtest.h>
#include "adaptive_dwa/costmap/PredictedObstacleLayer.hpp"
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

using namespace adaptive_dwa;

class PredictedObstacleLayerTest : public ::testing::Test {
protected:
  void SetUp() override {
    costmap_ = std::make_shared<nav2_costmap_2d::Costmap2D>(100, 100, 0.1, 0.0, 0.0, 0);
    layer_ = std::make_shared<PredictedObstacleLayer>();
  }

  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_;
  std::shared_ptr<PredictedObstacleLayer> layer_;
};

TEST_F(PredictedObstacleLayerTest, DefaultConstruction) {
  EXPECT_NE(layer_, nullptr);
}

TEST_F(PredictedObstacleLayerTest, AddPrediction) {
  ObstaclePrediction pred;
  pred.x = 1.0;
  pred.y = 1.0;
  pred.vx = 0.1;
  pred.vy = 0.0;
  pred.radius = 0.3;
  pred.timestamp = rclcpp::Clock().now();
  
  layer_->addPrediction(pred);
  
  auto obstacles = layer_->getPredictions();
  EXPECT_GT(obstacles.size(), 0);
}

TEST_F(PredictedObstacleLayerTest, UpdateCosts) {
  ObstaclePrediction pred;
  pred.x = 5.0;
  pred.y = 5.0;
  pred.vx = 0.0;
  pred.vy = 0.0;
  pred.radius = 0.3;
  pred.timestamp = rclcpp::Clock().now();
  
  layer_->addPrediction(pred);
  
  double min_x = 0.0, min_y = 0.0, max_x = 10.0, max_y = 10.0;
  layer_->updateBounds(5.0, 5.0, 0.0, &min_x, &min_y, &max_x, &max_y);
  
  layer_->updateCosts(*costmap_, 0, 0, 100, 100);
  
  unsigned int mx, my;
  costmap_->worldToMap(5.0, 5.0, mx, my);
  
  unsigned char cost = costmap_->getCost(mx, my);
  EXPECT_GT(cost, 0);
}

TEST_F(PredictedObstacleLayerTest, ClearPredictions) {
  ObstaclePrediction pred;
  pred.x = 1.0;
  pred.y = 1.0;
  pred.radius = 0.3;
  pred.timestamp = rclcpp::Clock().now();
  
  layer_->addPrediction(pred);
  layer_->clearPredictions();
  
  auto obstacles = layer_->getPredictions();
  EXPECT_EQ(obstacles.size(), 0);
}

TEST_F(PredictedObstacleLayerTest, TimeoutPredictions) {
  ObstaclePrediction pred;
  pred.x = 1.0;
  pred.y = 1.0;
  pred.radius = 0.3;
  pred.timestamp = rclcpp::Clock().now() - rclcpp::Duration::from_seconds(10.0);
  
  layer_->addPrediction(pred);
  
  layer_->processPredictions(rclcpp::Clock().now().seconds());
  
  auto obstacles = layer_->getPredictions();
  EXPECT_EQ(obstacles.size(), 0);
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
