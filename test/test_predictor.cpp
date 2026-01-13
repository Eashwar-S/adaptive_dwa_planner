#include <gtest/gtest.h>
#include "adaptive_dwa/prediction/Predictor.hpp"
#include "adaptive_dwa/prediction/CpuPredictor.hpp"

using namespace adaptive_dwa;

TEST(PredictorTest, CpuPredictorInitialization) {
  CpuPredictor predictor;
  
  EXPECT_TRUE(predictor.initialize());
  
  predictor.cleanup();
}

TEST(PredictorTest, PredictSingleObstacle) {
  CpuPredictor predictor;
  predictor.initialize();
  
  std::vector<std::vector<double>> obstacles = {{1.0, 0.0, 0.1, 0.0}};
  
  auto predictions = predictor.predictObstacles(obstacles, 0.1, 1.0);
  
  EXPECT_EQ(predictions.size(), 1);
  EXPECT_GT(predictions[0].size(), 0);
  
  predictor.cleanup();
}

TEST(PredictorTest, PredictMultipleObstacles) {
  CpuPredictor predictor;
  predictor.initialize();
  
  std::vector<std::vector<double>> obstacles = {
    {1.0, 0.0, 0.1, 0.0},
    {0.0, 1.0, 0.0, 0.1},
    {-1.0, 0.0, -0.1, 0.0}
  };
  
  auto predictions = predictor.predictObstacles(obstacles, 0.1, 1.0);
  
  EXPECT_EQ(predictions.size(), 3);
  
  for (const auto& pred : predictions) {
    EXPECT_GT(pred.size(), 0);
  }
  
  predictor.cleanup();
}

TEST(PredictorTest, ObstacleVelocityConstraint) {
  CpuPredictor predictor;
  predictor.setVelocityModel(0.5, 0.1);
  predictor.initialize();
  
  std::vector<std::vector<double>> obstacles = {{0.0, 0.0, 1.0, 1.0}};
  
  auto predictions = predictor.predictObstacles(obstacles, 0.1, 1.0);
  
  EXPECT_EQ(predictions.size(), 1);
  
  double vx_final = predictions[0][predictions[0].size() - 4];
  double vy_final = predictions[0][predictions[0].size() - 3];
  
  double speed = std::sqrt(vx_final * vx_final + vy_final * vy_final);
  EXPECT_LE(speed, 0.5);
  
  predictor.cleanup();
}

TEST(PredictorTest, EmptyObstacles) {
  CpuPredictor predictor;
  predictor.initialize();
  
  std::vector<std::vector<double>> obstacles;
  
  auto predictions = predictor.predictObstacles(obstacles, 0.1, 1.0);
  
  EXPECT_EQ(predictions.size(), 0);
  
  predictor.cleanup();
}

TEST(PredictorTest, SetVelocityModel) {
  CpuPredictor predictor;
  
  predictor.setVelocityModel(2.0, 1.0);
  
  EXPECT_NO_THROW(predictor.initialize());
  
  predictor.cleanup();
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
