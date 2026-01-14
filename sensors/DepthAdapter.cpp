#include "DepthAdapter.hpp"
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/kdtree/kdtree_flann.h>

namespace adaptive_dwa {

DepthAdapter::DepthAdapter(rclcpp::Node::SharedPtr node, 
                          std::shared_ptr<tf2_ros::Buffer> tf_buffer)
  : SensorAdapter(node), tf_buffer_(tf_buffer),
    cluster_tolerance_(0.15), min_cluster_size_(10), max_cluster_size_(500),
    ground_filter_threshold_(0.1), obstacle_id_counter_(0) {
}

void DepthAdapter::processPointCloud2(const sensor_msgs::msg::PointCloud2& cloud) {
  try {
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::fromROSMsg(cloud, *pcl_cloud);

    if (pcl_cloud->empty()) {
      return;
    }

    filterPointCloud(pcl_cloud);

    std::vector<DetectedObstacle> obstacles;
    clusterObstacles(*pcl_cloud);

    transformToGlobalFrame(obstacles);
    updateObstacles(obstacles);

  } catch (const std::exception& ex) {
    RCLCPP_ERROR(node_->get_logger(), "Exception in DepthAdapter: %s", ex.what());
  }
}

void DepthAdapter::filterPointCloud(pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud) {
  pcl::StatisticalOutlierRemoval<pcl::PointXYZRGB> sor;
  sor.setInputCloud(cloud);
  sor.setMeanK(10);
  sor.setStddevMulThresh(1.0);
  sor.filter(*cloud);

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZRGB>);
  pcl::VoxelGrid<pcl::PointXYZRGB> voxel_filter;
  voxel_filter.setInputCloud(cloud);
  voxel_filter.setLeafSize(0.05, 0.05, 0.05);
  voxel_filter.filter(*cloud);

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr ground_filtered(new pcl::PointCloud<pcl::PointXYZRGB>);
  for (const auto& point : cloud->points) {
    if (point.z > ground_filter_threshold_) {
      ground_filtered->points.push_back(point);
    }
  }
  *cloud = *ground_filtered;
}

void DepthAdapter::clusterObstacles(const pcl::PointCloud<pcl::PointXYZRGB>& cloud) {
  std::vector<DetectedObstacle> obstacles;

  pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud_ptr(
    new pcl::PointCloud<pcl::PointXYZRGB>(cloud));

  pcl::search::KdTree<pcl::PointXYZRGB>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZRGB>);
  tree->setInputCloud(cloud_ptr);

  std::vector<pcl::PointIndices> cluster_indices;
  pcl::EuclideanClusterExtraction<pcl::PointXYZRGB> ec;
  ec.setClusterTolerance(cluster_tolerance_);
  ec.setMinClusterSize(min_cluster_size_);
  ec.setMaxClusterSize(max_cluster_size_);
  ec.setSearchMethod(tree);
  ec.setInputCloud(cloud_ptr);
  ec.extract(cluster_indices);

  extractObstaclesFromClusters(cluster_indices, cloud, obstacles);

  transformToGlobalFrame(obstacles);
  updateObstacles(obstacles);
}

void DepthAdapter::extractObstaclesFromClusters(
  const std::vector<pcl::PointIndices>& cluster_indices,
  const pcl::PointCloud<pcl::PointXYZRGB>& cloud,
  std::vector<DetectedObstacle>& obstacles) {

  for (const auto& indices : cluster_indices) {
    if (indices.indices.size() < static_cast<size_t>(min_cluster_size_)) {
      continue;
    }

    double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    size_t count = 0;

    for (const auto& idx : indices.indices) {
      const auto& point = cloud[idx];

      double dist = std::sqrt(point.x * point.x + point.y * point.y + point.z * point.z);
      if (dist < min_obstacle_distance_ || dist > max_obstacle_distance_) {
        continue;
      }

      if (point.z < min_obstacle_height_ || point.z > max_obstacle_height_) {
        continue;
      }

      sum_x += point.x;
      sum_y += point.y;
      sum_z += point.z;
      count++;
    }

    if (count == 0) {
      continue;
    }

    DetectedObstacle obs;
    obs.x = sum_x / count;
    obs.y = sum_y / count;
    obs.z = sum_z / count;
    obs.vx = 0.0;
    obs.vy = 0.0;
    obs.vz = 0.0;
    obs.radius = cluster_tolerance_;
    obs.timestamp = clock_.now();
    obs.id = obstacle_id_counter_++;

    obstacles.push_back(obs);
  }
}

void DepthAdapter::transformToGlobalFrame(std::vector<DetectedObstacle>& obstacles) {
  if (sensor_frame_.empty() || global_frame_.empty() || sensor_frame_ == global_frame_) {
    return;
  }

  for (auto& obs : obstacles) {
    geometry_msgs::msg::PointStamped sensor_point;
    sensor_point.header.stamp = clock_.now();
    sensor_point.header.frame_id = sensor_frame_;
    sensor_point.point.x = obs.x;
    sensor_point.point.y = obs.y;
    sensor_point.point.z = obs.z;

    try {
      geometry_msgs::msg::PointStamped global_point;
      tf_buffer_->transform(sensor_point, global_point, global_frame_);

      obs.x = global_point.point.x;
      obs.y = global_point.point.y;
      obs.z = global_point.point.z;
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN(node_->get_logger(), "Transform error: %s", ex.what());
    }
  }
}

}
