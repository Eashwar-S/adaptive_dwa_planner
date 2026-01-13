#include <gtest/gtest.h>
#include "adaptive_dwa/planner/TrajectoryEvaluator.hpp"
#include "adaptive_dwa/planner/TrajectorySampler.hpp"
#include "adaptive_dwa/planner/CostFunction.hpp"
#include "adaptive_dwa/planner/CpuBackend.hpp"

using namespace adaptive_dwa;

TEST(TrajectoryEvaluatorTest, DefaultConstruction) {
  TrajectoryEvaluator evaluator;
}

TEST(TrajectoryEvaluatorTest, EvaluateTrajectory) {
  TrajectoryEvaluator evaluator;
  auto backend = std::make_shared<CpuBackend>();
  backend->initialize();
  evaluator.setBackend(backend);
  
  TrajectoryPoint start{0.0, 0.0, 0.0, 0.0};
  
  auto traj = evaluator.evaluateTrajectory(0.3, 0.1, start, 0.05, 1.0);
  
  EXPECT_EQ(traj.vx, 0.3);
  EXPECT_EQ(traj.vw, 0.1);
  EXPECT_GT(traj.points.size(), 0);
}

TEST(TrajectoryEvaluatorTest, EvaluateMultipleVelocities) {
  TrajectoryEvaluator evaluator;
  auto backend = std::make_shared<CpuBackend>();
  backend->initialize();
  evaluator.setBackend(backend);
  
  std::vector<std::pair<double, double>> velocities = {{0.2, 0.0}, {0.3, 0.1}, {0.1, -0.1}};
  TrajectoryPoint start{0.0, 0.0, 0.0, 0.0};
  
  auto trajectories = evaluator.evaluateVelocities(velocities, start, 0.05, 1.0, {});
  
  EXPECT_EQ(trajectories.size(), 3);
  
  for (const auto& traj : trajectories) {
    EXPECT_GT(traj.points.size(), 0);
  }
}

TEST(TrajectoryEvaluatorTest, SelectBestTrajectory) {
  TrajectoryEvaluator evaluator;
  
  Trajectory traj1;
  traj1.vx = 0.2;
  traj1.vw = 0.0;
  traj1.cost = 10.0;
  
  Trajectory traj2;
  traj2.vx = 0.3;
  traj2.vw = 0.1;
  traj2.cost = 5.0;
  
  Trajectory traj3;
  traj3.vx = 0.1;
  traj3.vw = -0.1;
  traj3.cost = 15.0;
  
  std::vector<Trajectory> trajectories = {traj1, traj2, traj3};
  
  auto best = evaluator.selectBestTrajectory(trajectories);
  
  EXPECT_DOUBLE_EQ(best.vx, 0.3);
  EXPECT_DOUBLE_EQ(best.vw, 0.1);
  EXPECT_DOUBLE_EQ(best.cost, 5.0);
}

TEST(TrajectoryEvaluatorTest, EmptyTrajectories) {
  TrajectoryEvaluator evaluator;
  std::vector<Trajectory> trajectories;
  
  auto best = evaluator.selectBestTrajectory(trajectories);
  
  EXPECT_DOUBLE_EQ(best.vx, 0.0);
  EXPECT_DOUBLE_EQ(best.vw, 0.0);
  EXPECT_EQ(best.cost, std::numeric_limits<double>::max());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
