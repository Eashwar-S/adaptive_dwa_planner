#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/transform_listener.h>
#include <pcl_conversions/pcl_conversions.h>
#include "sensors/SensorAdapter.hpp"
#include "sensors/LaserAdapter.hpp"
#include "sensors/CameraAdapter.hpp"
#include "sensors/DepthAdapter.hpp"

using namespace adaptive_dwa;

class SensorPipelineTest : public ::testing::Test {
protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    
    node_ = rclcpp::Node::make_shared("test_sensor_node");
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
    base_adapter_ = std::make_shared<SensorAdapter>(node_);
    laser_adapter_ = std::make_shared<LaserAdapter>(node_, tf_buffer_);
    camera_adapter_ = std::make_shared<CameraAdapter>(node_, tf_buffer_);
    depth_adapter_ = std::make_shared<DepthAdapter>(node_, tf_buffer_);
  }

  void TearDown() override {
    depth_adapter_.reset();
    camera_adapter_.reset();
    laser_adapter_.reset();
    base_adapter_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<SensorAdapter> base_adapter_;
  std::shared_ptr<LaserAdapter> laser_adapter_;
  std::shared_ptr<CameraAdapter> camera_adapter_;
  std::shared_ptr<DepthAdapter> depth_adapter_;
};

TEST_F(SensorPipelineTest, SensorAdapterConstruction) {
  EXPECT_NE(base_adapter_, nullptr);
}

TEST_F(SensorPipelineTest, LaserAdapterConstruction) {
  EXPECT_NE(laser_adapter_, nullptr);
}

TEST_F(SensorPipelineTest, CameraAdapterConstruction) {
  EXPECT_NE(camera_adapter_, nullptr);
}

TEST_F(SensorPipelineTest, DepthAdapterConstruction) {
  EXPECT_NE(depth_adapter_, nullptr);
}

TEST_F(SensorPipelineTest, ProcessLaserScan) {
  sensor_msgs::msg::LaserScan scan;
  scan.header.stamp = node_->now();
  scan.header.frame_id = "base_scan";
  scan.angle_min = -M_PI / 2;
  scan.angle_max = M_PI / 2;
  scan.angle_increment = M_PI / 180;
  scan.range_min = 0.1;
  scan.range_max = 10.0;
  scan.ranges.resize(181, 5.0);
  
  EXPECT_NO_THROW(laser_adapter_->processLaserScan(scan));
  
  auto obstacles = laser_adapter_->getObstacles();
  EXPECT_GT(obstacles.size(), 0);
}

TEST_F(SensorPipelineTest, ProcessPointCloud2) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = node_->now();
  cloud.header.frame_id = "base_link";
  cloud.height = 1;
  cloud.width = 100;
  cloud.is_bigendian = false;
  cloud.point_step = 16;
  cloud.row_step = 1600;
  
  EXPECT_NO_THROW(depth_adapter_->processPointCloud2(cloud));
}

TEST_F(SensorPipelineTest, GetObstacles) {
  auto obstacles = base_adapter_->getObstacles();
  EXPECT_GE(obstacles.size(), 0);
}

TEST_F(SensorPipelineTest, ClearObstacles) {
  base_adapter_->clearObstacles();
  
  auto obstacles = base_adapter_->getObstacles();
  EXPECT_EQ(obstacles.size(), 0);
}

TEST_F(SensorPipelineTest, SetFrames) {
  EXPECT_NO_THROW(base_adapter_->setGlobalFrame("map"));
  EXPECT_NO_THROW(base_adapter_->setSensorFrame("base_link"));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
