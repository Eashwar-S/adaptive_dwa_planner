#pragma once

#include "SensorAdapter.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

namespace adaptive_dwa {

class DepthAdapter : public SensorAdapter {
public:
  DepthAdapter(rclcpp::Node::SharedPtr node, 
               std::shared_ptr<tf2_ros::Buffer> tf_buffer);
  ~DepthAdapter() override = default;

  void processPointCloud2(const sensor_msgs::msg::PointCloud2& cloud) override;

private:
  void filterPointCloud(pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud);
  void clusterObstacles(const pcl::PointCloud<pcl::PointXYZRGB>& cloud);
  void extractObstaclesFromClusters(
    const std::vector<pcl::PointIndices>& cluster_indices,
    const pcl::PointCloud<pcl::PointXYZRGB>& cloud,
    std::vector<DetectedObstacle>& obstacles);
  void transformToGlobalFrame(std::vector<DetectedObstacle>& obstacles);

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  double cluster_tolerance_;
  int min_cluster_size_;
  int max_cluster_size_;
  double ground_filter_threshold_;
  int obstacle_id_counter_;
};

}
