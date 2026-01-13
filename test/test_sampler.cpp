#include <gtest/gtest.h>
#include "adaptive_dwa/planner/TrajectorySampler.hpp"

using namespace adaptive_dwa;

TEST(TrajectorySamplerTest, DefaultConstruction) {
  TrajectorySampler sampler;
  
  auto velocities = sampler.sampleVelocities();
  EXPECT_GT(velocities.size(), 0);
}

TEST(TrajectorySamplerTest, SetVelWindow) {
  TrajectorySampler sampler;
  sampler.setVelWindow(0.0, 1.0, -0.5, 0.5);
  
  auto velocities = sampler.sampleVelocities();
  
  for (const auto& vel : velocities) {
    EXPECT_GE(vel.first, 0.0);
    EXPECT_LE(vel.first, 1.0);
    EXPECT_GE(vel.second, -0.5);
    EXPECT_LE(vel.second, 0.5);
  }
}

TEST(TrajectorySamplerTest, SetResolution) {
  TrajectorySampler sampler;
  sampler.setResolution(5, 3);
  
  auto velocities = sampler.sampleVelocities();
  EXPECT_EQ(velocities.size(), 15);
}

TEST(TrajectorySamplerTest, ZeroResolution) {
  TrajectorySampler sampler;
  sampler.setResolution(1, 1);
  sampler.setVelWindow(0.5, 0.5, 0.3, 0.3);
  
  auto velocities = sampler.sampleVelocities();
  EXPECT_EQ(velocities.size(), 1);
  EXPECT_DOUBLE_EQ(velocities[0].first, 0.5);
  EXPECT_DOUBLE_EQ(velocities[0].second, 0.3);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
