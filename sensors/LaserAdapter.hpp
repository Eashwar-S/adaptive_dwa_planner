#pragma once

#include "SensorAdapter.hpp"
#include <laser_geometry/laser_geometry.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

namespace adaptive_dwa {

class LaserAdapter : public SensorAdapter {
public:
  LaserAdapter(rclcpp::Node::SharedPtr node, 
                std::shared_ptr<tf2_ros::Buffer> tf_buffer);
  ~LaserAdapter() override = default;

  void processLaserScan(const sensor_msgs::msg::LaserScan& scan) override;

private:
  void clusterObstacles(const pcl::PointCloud<pcl::PointXYZ>& cloud);
  void extractObstaclesFromCloud(const pcl::PointCloud<pcl::PointXYZ>& cloud);
  void transformToGlobalFrame(std::vector<DetectedObstacle>& obstacles);

  laser_geometry::LaserProjection projector_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  double cluster_tolerance_;
  int min_cluster_size_;
  int max_cluster_size_;
  int obstacle_id_counter_;
};

}
