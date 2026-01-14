#include "LaserAdapter.hpp"
#include <tf2_eigen/tf2_eigen.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/kdtree/kdtree_flann.h>

namespace adaptive_dwa {

LaserAdapter::LaserAdapter(rclcpp::Node::SharedPtr node, 
                             std::shared_ptr<tf2_ros::Buffer> tf_buffer)
  : SensorAdapter(node), tf_buffer_(tf_buffer), 
    cluster_tolerance_(0.15), min_cluster_size_(3), max_cluster_size_(100),
    obstacle_id_counter_(0) {
}

void LaserAdapter::processLaserScan(const sensor_msgs::msg::LaserScan& scan) {
  try {
    sensor_msgs::msg::PointCloud2 cloud_msg;
    projector_.transformLaserScanToPointCloud(scan.header.frame_id, scan, cloud_msg, *tf_buffer_);

    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(cloud_msg, cloud);

    if (cloud.empty()) {
      return;
    }

    extractObstaclesFromCloud(cloud);

  } catch (const tf2::TransformException& ex) {
    RCLCPP_WARN(node_->get_logger(), "Transform error: %s", ex.what());
  }
}

void LaserAdapter::extractObstaclesFromCloud(const pcl::PointCloud<pcl::PointXYZ>& cloud) {
  std::vector<DetectedObstacle> new_obstacles;

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ptr(new pcl::PointCloud<pcl::PointXYZ>(cloud));

  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  tree->setInputCloud(cloud_ptr);

  std::vector<pcl::PointIndices> cluster_indices;
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
  ec.setClusterTolerance(cluster_tolerance_);
  ec.setMinClusterSize(min_cluster_size_);
  ec.setMaxClusterSize(max_cluster_size_);
  ec.setSearchMethod(tree);
  ec.setInputCloud(cloud_ptr);
  ec.extract(cluster_indices);

  for (const auto& indices : cluster_indices) {
    if (indices.indices.size() < static_cast<size_t>(min_cluster_size_)) {
      continue;
    }

    double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    size_t count = 0;

    for (const auto& idx : indices.indices) {
      const auto& point = cloud[idx];

      double dist = std::sqrt(point.x * point.x + point.y * point.y);
      if (dist < min_obstacle_distance_ || dist > max_obstacle_distance_) {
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

    new_obstacles.push_back(obs);
  }

  transformToGlobalFrame(new_obstacles);
  updateObstacles(new_obstacles);
}

void LaserAdapter::transformToGlobalFrame(std::vector<DetectedObstacle>& obstacles) {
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
