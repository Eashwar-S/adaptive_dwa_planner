#ifdef CUDA_FOUND
#include "adaptive_dwa/planner/GpuBackend.hpp"
#include <cuda_runtime.h>
#include <cmath>
#include <algorithm>

namespace adaptive_dwa {

__global__ void rolloutKernel(const double* vx_list, const double* vw_list,
                               double* trajectories, double start_x, double start_y, 
                               double start_theta, double dt, int num_steps) {
  int idx = blockIdx.x * blockDim.x + threadIdx.x;
  
  double vx = vx_list[idx];
  double vw = vw_list[idx];
  
  double x = start_x;
  double y = start_y;
  double theta = start_theta;
  
  for (int i = 0; i < num_steps; ++i) {
    int out_idx = idx * num_steps * 3 + i * 3;
    trajectories[out_idx + 0] = x;
    trajectories[out_idx + 1] = y;
    trajectories[out_idx + 2] = theta;
    
    if (fabs(vw) < 0.001) {
      x += vx * dt * cos(theta);
      y += vx * dt * sin(theta);
    } else {
      x += (vx / vw) * (sin(theta + vw * dt) - sin(theta));
      y += (vx / vw) * (cos(theta) - cos(theta + vw * dt));
      theta += vw * dt;
    }
  }
}

GpuBackend::GpuBackend()
  : initialized_(false), gpu_device_id_(0) {
}

bool GpuBackend::initialize() {
  cudaError_t error = cudaGetDevice(&gpu_device_id_);
  if (error != cudaSuccess) {
    return false;
  }
  
  cudaDeviceProp prop;
  cudaGetDeviceProperties(&prop, gpu_device_id_);
  
  initialized_ = true;
  return true;
}

void GpuBackend::cleanup() {
  initialized_ = false;
}

std::vector<std::vector<double>> GpuBackend::rolloutTrajectories(
  const std::vector<std::pair<double, double>>& velocities,
  const std::vector<double>& start_pose,
  double dt, double horizon) {

  std::vector<std::vector<double>> result;
  
  if (velocities.empty() || start_pose.size() < 3 || !initialized_) {
    return result;
  }

  int num_velocities = velocities.size();
  int num_steps = static_cast<int>(horizon / dt) + 1;

  double* d_vx_list;
  double* d_vw_list;
  double* d_trajectories;

  cudaError_t err;
  err = cudaMalloc(&d_vx_list, num_velocities * sizeof(double));
  if (err != cudaSuccess) return result;
  
  err = cudaMalloc(&d_vw_list, num_velocities * sizeof(double));
  if (err != cudaSuccess) {
    cudaFree(d_vx_list);
    return result;
  }
  
  err = cudaMalloc(&d_trajectories, num_velocities * num_steps * 3 * sizeof(double));
  if (err != cudaSuccess) {
    cudaFree(d_vx_list);
    cudaFree(d_vw_list);
    return result;
  }

  std::vector<double> vx_list(num_velocities);
  std::vector<double> vw_list(num_velocities);
  for (int i = 0; i < num_velocities; ++i) {
    vx_list[i] = velocities[i].first;
    vw_list[i] = velocities[i].second;
  }

  cudaMemcpy(d_vx_list, vx_list.data(), num_velocities * sizeof(double), cudaMemcpyHostToDevice);
  cudaMemcpy(d_vw_list, vw_list.data(), num_velocities * sizeof(double), cudaMemcpyHostToDevice);

  int threads_per_block = 256;
  int blocks_per_grid = (num_velocities + threads_per_block - 1) / threads_per_block;
  
  rolloutKernel<<<blocks_per_grid, threads_per_block>>>(
    d_vx_list, d_vw_list, d_trajectories,
    start_pose[0], start_pose[1], start_pose[2], dt, num_steps);
  
  cudaDeviceSynchronize();

  std::vector<double> h_trajectories(num_velocities * num_steps * 3);
  cudaMemcpy(h_trajectories.data(), d_trajectories, 
             num_velocities * num_steps * 3 * sizeof(double), cudaMemcpyDeviceToHost);

  for (int i = 0; i < num_velocities; ++i) {
    std::vector<double> traj;
    traj.reserve(num_steps * 3);
    for (int j = 0; j < num_steps * 3; ++j) {
      traj.push_back(h_trajectories[i * num_steps * 3 + j]);
    }
    result.push_back(traj);
  }

  cudaFree(d_vx_list);
  cudaFree(d_vw_list);
  cudaFree(d_trajectories);

  return result;
}

}

#endif
