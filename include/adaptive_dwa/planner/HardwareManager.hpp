#pragma once

#include "ComputeBackend.hpp"
#include <vector>
#include <mutex>
#include <thread>
#include <atomic>

namespace adaptive_dwa {

class HardwareManager {
public:
  HardwareManager();
  ~HardwareManager() = default;

  bool initialize();
  void cleanup();

  bool hasGPU() const;
  ComputeBackendType getPreferredBackend() const;
  int getNumCPUThreads() const;

  void setForceCPU(bool force);
  void setForceGPU(bool force);

private:
  bool detectGPU();
  int countCPUThreads();

  bool gpu_available_;
  bool force_cpu_;
  bool force_gpu_;
  int num_cpu_threads_;
  mutable std::mutex mutex_;
};

}
