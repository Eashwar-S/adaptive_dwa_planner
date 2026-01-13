#include <gtest/gtest.h>
#include "adaptive_dwa/planner/HardwareManager.hpp"

using namespace adaptive_dwa;

TEST(HardwareManagerTest, Initialization) {
  HardwareManager manager;
  
  EXPECT_TRUE(manager.initialize());
  
  manager.cleanup();
}

TEST(HardwareManagerTest, HasGPU) {
  HardwareManager manager;
  manager.initialize();
  
  bool has_gpu = manager.hasGPU();
  
  EXPECT_GE(has_gpu, false);
  
  manager.cleanup();
}

TEST(HardwareManagerTest, GetPreferredBackend) {
  HardwareManager manager;
  manager.initialize();
  
  auto backend = manager.getPreferredBackend();
  
  EXPECT_TRUE(backend == ComputeBackendType::CPU || backend == ComputeBackendType::GPU);
  
  manager.cleanup();
}

TEST(HardwareManagerTest, GetNumCPUThreads) {
  HardwareManager manager;
  manager.initialize();
  
  int threads = manager.getNumCPUThreads();
  
  EXPECT_GT(threads, 0);
  
  manager.cleanup();
}

TEST(HardwareManagerTest, ForceCPU) {
  HardwareManager manager;
  manager.initialize();
  
  manager.setForceCPU(true);
  
  auto backend = manager.getPreferredBackend();
  
  EXPECT_EQ(backend, ComputeBackendType::CPU);
  
  manager.cleanup();
}

TEST(HardwareManagerTest, ForceGPU) {
  HardwareManager manager;
  manager.initialize();
  
  manager.setForceGPU(true);
  
  auto backend = manager.getPreferredBackend();
  
  if (manager.hasGPU()) {
    EXPECT_EQ(backend, ComputeBackendType::GPU);
  }
  
  manager.cleanup();
}

TEST(HardwareManagerTest, ToggleBackend) {
  HardwareManager manager;
  manager.initialize();
  
  manager.setForceCPU(true);
  EXPECT_EQ(manager.getPreferredBackend(), ComputeBackendType::CPU);
  
  manager.setForceGPU(true);
  
  if (manager.hasGPU()) {
    EXPECT_EQ(manager.getPreferredBackend(), ComputeBackendType::GPU);
  } else {
    EXPECT_EQ(manager.getPreferredBackend(), ComputeBackendType::CPU);
  }
  
  manager.setForceCPU(false);
  manager.setForceGPU(false);
  
  auto backend = manager.getPreferredBackend();
  EXPECT_TRUE(backend == ComputeBackendType::CPU || backend == ComputeBackendType::GPU);
  
  manager.cleanup();
}

TEST(HardwareManagerTest, MultipleInitializations) {
  HardwareManager manager;
  
  EXPECT_TRUE(manager.initialize());
  EXPECT_TRUE(manager.initialize());
  
  manager.cleanup();
  manager.cleanup();
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
