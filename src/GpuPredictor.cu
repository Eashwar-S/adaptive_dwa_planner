#ifdef CUDA_FOUND
#include "adaptive_dwa/prediction/GpuPredictor.hpp"
#include <cuda_runtime.h>
#include <cmath>
#include <algorithm>

namespace adaptive_dwa {

__global__ void predictObstaclesKernel(const double* obstacles, double* predictions,
                                        int num_obstacles, int num_steps,
                                        double dt, double max_vel) {
  int obs_idx = blockIdx.x * blockDim.x + threadIdx.x;
  
  if (obs_idx >= num_obstacles) return;
  
  double x = obstacles[obs_idx * 4 + 0];
  double y = obstacles[obs_idx * 4 + 1];
  double vx = obstacles[obs_idx * 4 + 2];
  double vy = obstacles[obs_idx * 4 + 3];
  
  for (int i = 0; i < num_steps; ++i) {
    int out_idx = obs_idx * num_steps * 4 + i * 4;
    predictions[out_idx + 0] = x;
    predictions[out_idx + 1] = y;
    predictions[out_idx + 2] = vx;
    predictions[out_idx + 3] = vy;
    
    x += vx * dt;
    y += vy * dt;
    
    double speed = sqrt(vx * vx + vy * vy);
    if (speed > max_vel) {
      vx *= max_vel / speed;
      vy *= max_vel / speed;
    }
  }
}

GpuPredictor::GpuPredictor()
  : Predictor(), initialized_(false) {
  max_vel_ = 1.0;
  max_acc_ = 0.5;
}

bool GpuPredictor::initialize() {
  int device_count = 0;
  cudaError_t error = cudaGetDeviceCount(&device_count);
  if (error != cudaSuccess || device_count == 0) {
    return false;
  }
  
  initialized_ = true;
  return true;
}

void GpuPredictor::cleanup() {
  initialized_ = false;
}

std::vector<std::vector<double>> GpuPredictor::predictObstacles(
  const std::vector<std::vector<double>>& current_obstacles,
  double dt, double horizon) {

  std::vector<std::vector<double>> result;
  
  if (!initialized_ || current_obstacles.empty()) {
    return result;
  }

  int num_obstacles = current_obstacles.size();
  int num_steps = static_cast<int>(horizon / dt) + 1;

  double* d_obstacles;
  double* d_predictions;

  cudaError_t err;
  err = cudaMalloc(&d_obstacles, num_obstacles * 4 * sizeof(double));
  if (err != cudaSuccess) return result;
  
  err = cudaMalloc(&d_predictions, num_obstacles * num_steps * 4 * sizeof(double));
  if (err != cudaSuccess) {
    cudaFree(d_obstacles);
    return result;
  }

  std::vector<double> h_obstacles(num_obstacles * 4);
  for (int i = 0; i < num_obstacles; ++i) {
    h_obstacles[i * 4 + 0] = current_obstacles[i].size() > 0 ? current_obstacles[i][0] : 0.0;
    h_obstacles[i * 4 + 1] = current_obstacles[i].size() > 1 ? current_obstacles[i][1] : 0.0;
    h_obstacles[i * 4 + 2] = current_obstacles[i].size() > 2 ? current_obstacles[i][2] : 0.0;
    h_obstacles[i * 4 + 3] = current_obstacles[i].size() > 3 ? current_obstacles[i][3] : 0.0;
  }

  cudaMemcpy(d_obstacles, h_obstacles.data(), num_obstacles * 4 * sizeof(double), cudaMemcpyHostToDevice);

  int threads_per_block = 256;
  int blocks_per_grid = (num_obstacles + threads_per_block - 1) / threads_per_block;
  
  predictObstaclesKernel<<<blocks_per_grid, threads_per_block>>>(
    d_obstacles, d_predictions, num_obstacles, num_steps, dt, max_vel_);
  
  cudaDeviceSynchronize();

  std::vector<double> h_predictions(num_obstacles * num_steps * 4);
  cudaMemcpy(h_predictions.data(), d_predictions, 
             num_obstacles * num_steps * 4 * sizeof(double), cudaMemcpyDeviceToHost);

  for (int i = 0; i < num_obstacles; ++i) {
    std::vector<double> pred;
    pred.reserve(num_steps * 4);
    for (int j = 0; j < num_steps * 4; ++j) {
      pred.push_back(h_predictions[i * num_steps * 4 + j]);
    }
    result.push_back(pred);
  }

  cudaFree(d_obstacles);
  cudaFree(d_predictions);

  return result;
}

void GpuPredictor::setVelocityModel(double max_vel, double max_acc) {
  max_vel_ = max_vel;
  max_acc_ = max_acc;
}

}

#endif
