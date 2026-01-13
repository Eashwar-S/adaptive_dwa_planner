#include "adaptive_dwa/planner/HardwareManager.hpp"
#include <omp.h>

namespace adaptive_dwa {

HardwareManager::HardwareManager()
  : gpu_available_(false), force_cpu_(false), force_gpu_(false), num_cpu_threads_(1) {
}

bool HardwareManager::initialize() {
  gpu_available_ = detectGPU();
  num_cpu_threads_ = countCPUThreads();
  return true;
}

void HardwareManager::cleanup() {
}

bool HardwareManager::hasGPU() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return gpu_available_;
}

ComputeBackendType HardwareManager::getPreferredBackend() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (force_cpu_) {
    return ComputeBackendType::CPU;
  }
  if (force_gpu_ && gpu_available_) {
    return ComputeBackendType::GPU;
  }
  return gpu_available_ ? ComputeBackendType::GPU : ComputeBackendType::CPU;
}

int HardwareManager::getNumCPUThreads() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return num_cpu_threads_;
}

void HardwareManager::setForceCPU(bool force) {
  std::lock_guard<std::mutex> lock(mutex_);
  force_cpu_ = force;
  if (force) force_gpu_ = false;
}

void HardwareManager::setForceGPU(bool force) {
  std::lock_guard<std::mutex> lock(mutex_);
  force_gpu_ = force;
  if (force) force_cpu_ = false;
}

bool HardwareManager::detectGPU() {
#ifdef CUDA_FOUND
  int device_count = 0;
  cudaError_t error = cudaGetDeviceCount(&device_count);
  return error == cudaSuccess && device_count > 0;
#else
  return false;
#endif
}

int HardwareManager::countCPUThreads() {
  int threads = omp_get_max_threads();
  return threads > 0 ? threads : 1;
}

}
