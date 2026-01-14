#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <vector>
#include <memory>
#include <mutex>

namespace adaptive_dwa {

struct DetectedObstacle {
  double x;
  double y;
  double z;
  double vx;
  double vy;
  double vz;
  double radius;
  rclcpp::Time timestamp;
  int id;
};

class SensorAdapter {
public:
  SensorAdapter(rclcpp::Node::SharedPtr node);
  virtual ~SensorAdapter() = default;

  virtual void processLaserScan(const sensor_msgs::msg::LaserScan& scan) {}
  virtual void processPointCloud2(const sensor_msgs::msg::PointCloud2& cloud) {}
  virtual void processImage(const sensor_msgs::msg::Image& image) {}

  std::vector<DetectedObstacle> getObstacles();
  void clearObstacles();

  void setGlobalFrame(const std::string& frame_id);
  void setSensorFrame(const std::string& frame_id);

protected:
  virtual void updateObstacles(const std::vector<DetectedObstacle>& new_obstacles);

  rclcpp::Node::SharedPtr node_;
  std::string global_frame_;
  std::string sensor_frame_;

  std::vector<DetectedObstacle> obstacles_;
  std::mutex obstacles_mutex_;

  rclcpp::Clock clock_;
  double obstacle_timeout_;
  double min_obstacle_distance_;
  double max_obstacle_distance_;
  double min_obstacle_height_;
  double max_obstacle_height_;
};

}
