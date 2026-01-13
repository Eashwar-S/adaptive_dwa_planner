# Adaptive DWA Planner

A hardware-adaptive Dynamic Window Approach (DWA) local planner for ROS2 with CPU/GPU acceleration capabilities.

## Features

- **Hardware-Adaptive Execution**: Automatically detects GPU availability and switches between CPU and GPU backends at runtime
- **Modular Architecture**: Separable prediction and trajectory evaluation modules
- **CUDA Acceleration**: GPU backend uses CUDA kernels for trajectory rollout and obstacle prediction
- **ROS2 Integration**: Nav2 controller plugin compatible with nav2_core::Controller
- **Parallel Processing**: CPU backend uses OpenMP for multi-threading

## Architecture

### Core Components

- **HardwareManager**: Detects hardware capabilities and selects appropriate compute backend
- **ComputeBackend**: Abstract base class for CPU and GPU implementations
- **CpuBackend/GpuBackend**: Platform-specific trajectory rollout implementations
- **TrajectorySampler**: Samples velocity pairs within dynamic window
- **TrajectoryEvaluator**: Simulates and scores trajectories
- **CostFunction**: Computes trajectory costs (goal distance, obstacle, path deviation, smoothness)
- **Predictor**: Predicts dynamic obstacle motion
- **CpuPredictor/GpuPredictor**: Platform-specific prediction implementations
- **DWAPlugin**: ROS2 Nav2 controller plugin

## Directory Structure

```
adaptive_dwa_planner/
├── CMakeLists.txt              # Build configuration
├── package.xml                 # ROS2 package manifest
├── plugins.xml                 # Pluginlib description
├── include/adaptive_dwa/
│   ├── planner/
│   │   ├── DWAPlanner.hpp
│   │   ├── TrajectorySampler.hpp
│   │   ├── TrajectoryEvaluator.hpp
│   │   ├── CostFunction.hpp
│   │   ├── HardwareManager.hpp
│   │   ├── ComputeBackend.hpp
│   │   ├── CpuBackend.hpp
│   │   └── GpuBackend.hpp
│   ├── prediction/
│   │   ├── Predictor.hpp
│   │   ├── CpuPredictor.hpp
│   │   └── GpuPredictor.hpp
│   └── ros/
│       └── DWAPlugin.hpp
├── src/
│   ├── DWAPlanner.cpp
│   ├── CpuBackend.cpp
│   ├── GpuBackend.cu
│   ├── CpuPredictor.cpp
│   ├── GpuPredictor.cu
│   └── ros_plugin.cpp
└── test/
    ├── test_sampler.cpp
    ├── test_evaluator.cpp
    ├── test_predictor.cpp
    └── test_hardware_manager.cpp
```

## Building

### Prerequisites

- ROS2 Humble/Foxy
- CUDA Toolkit (optional, for GPU support)
- OpenMP
- CMake 3.20+

### Build Instructions

```bash
cd adaptive_dwa_planner
colcon build --symlink-install
source install/setup.bash
```

### Without CUDA (CPU-only)

The CMake build automatically detects CUDA. If not found, it builds with CPU-only support.

## Configuration

The planner accepts the following ROS2 parameters:

- `sim_time`: Simulation time horizon (default: 1.7s)
- `sim_granularity`: Time step for simulation (default: 0.025s)
- `vx_samples`: Number of linear velocity samples (default: 20)
- `vth_samples`: Number of angular velocity samples (default: 20)
- `max_vel_x`: Maximum linear velocity (default: 0.5 m/s)
- `min_vel_x`: Minimum linear velocity (default: 0.0 m/s)
- `max_vel_theta`: Maximum angular velocity (default: 1.0 rad/s)
- `min_vel_theta`: Minimum angular velocity (default: -1.0 rad/s)
- `acc_lim_x`: Linear acceleration limit (default: 0.5 m/s²)
- `acc_lim_theta`: Angular acceleration limit (default: 0.5 rad/s²)
- `goal_distance_bias`: Weight for goal distance cost (default: 32.0)
- `obstacle_cost_bias`: Weight for obstacle cost (default: 0.01)
- `path_distance_bias`: Weight for path deviation cost (default: 0.0)

## Testing

Run unit tests:

```bash
colcon test --packages-select adaptive_dwa_planner
colcon test-result --all
```

## License

Apache-2.0
