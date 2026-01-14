#pragma once

#include "SensorAdapter.hpp"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace adaptive_dwa {

class CameraAdapter : public SensorAdapter {
public:
  CameraAdapter(rclcpp::Node::SharedPtr node, 
                std::shared_ptr<tf2_ros::Buffer> tf_buffer);
  ~CameraAdapter() override = default;

  void processImage(const sensor_msgs::msg::Image& image) override;

  void setCameraIntrinsics(double fx, double fy, double cx, double cy);
  void setDetectionThresholds(double conf_threshold, double nms_threshold);

private:
  void detectObjects(const cv::Mat& image, std::vector<cv::Rect>& detections);
  void estimateDepthFromDetections(
    const std::vector<cv::Rect>& detections,
    const sensor_msgs::msg::CameraInfo& camera_info);
  void detectionsToObstacles(
    const std::vector<cv::Rect>& detections,
    const sensor_msgs::msg::CameraInfo& camera_info,
    std::vector<DetectedObstacle>& obstacles);
  void transformToGlobalFrame(std::vector<DetectedObstacle>& obstacles);

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  double fx_, fy_, cx_, cy_;
  double conf_threshold_;
  double nms_threshold_;
  bool use_yolo_;

  cv::dnn::Net net_;
  std::vector<std::string> class_names_;
  int obstacle_id_counter_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  sensor_msgs::msg::CameraInfo::SharedPtr latest_camera_info_;
  std::mutex camera_info_mutex_;
};

}
