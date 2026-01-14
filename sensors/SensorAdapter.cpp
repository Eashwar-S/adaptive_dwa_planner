#include "SensorAdapter.hpp"
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <algorithm>

namespace adaptive_dwa {

SensorAdapter::SensorAdapter(rclcpp::Node::SharedPtr node)
  : node_(node), clock_(RCL_ROS_TIME), obstacle_timeout_(1.0),
    min_obstacle_distance_(0.1), max_obstacle_distance_(10.0),
    min_obstacle_height_(0.0), max_obstacle_height_(2.0) {
}

void SensorAdapter::setGlobalFrame(const std::string& frame_id) {
  global_frame_ = frame_id;
}

void SensorAdapter::setSensorFrame(const std::string& frame_id) {
  sensor_frame_ = frame_id;
}

std::vector<DetectedObstacle> SensorAdapter::getObstacles() {
  std::lock_guard<std::mutex> lock(obstacles_mutex_);

  auto current_time = clock_.now();

  auto it = obstacles_.begin();
  while (it != obstacles_.end()) {
    double age = (current_time - it->timestamp).seconds();

    if (age > obstacle_timeout_) {
      it = obstacles_.erase(it);
    } else {
      ++it;
    }
  }

  return obstacles_;
}

void SensorAdapter::clearObstacles() {
  std::lock_guard<std::mutex> lock(obstacles_mutex_);
  obstacles_.clear();
}

void SensorAdapter::updateObstacles(const std::vector<DetectedObstacle>& new_obstacles) {
  std::lock_guard<std::mutex> lock(obstacles_mutex_);

  for (const auto& new_obs : new_obstacles) {
    bool found = false;

    for (auto& existing_obs : obstacles_) {
      if (existing_obs.id == new_obs.id) {
        existing_obs.x = new_obs.x;
        existing_obs.y = new_obs.y;
        existing_obs.z = new_obs.z;
        existing_obs.vx = new_obs.vx;
        existing_obs.vy = new_obs.vy;
        existing_obs.vz = new_obs.vz;
        existing_obs.timestamp = new_obs.timestamp;
        found = true;
        break;
      }
    }

    if (!found) {
      obstacles_.push_back(new_obs);
    }
  }
}

}
