#include "CameraAdapter.hpp"

namespace adaptive_dwa {

CameraAdapter::CameraAdapter(rclcpp::Node::SharedPtr node, 
                             std::shared_ptr<tf2_ros::Buffer> tf_buffer)
  : SensorAdapter(node), tf_buffer_(tf_buffer),
    fx_(500.0), fy_(500.0), cx_(320.0), cy_(240.0),
    conf_threshold_(0.5), nms_threshold_(0.4),
    use_yolo_(false), obstacle_id_counter_(0) {

  std::string camera_info_topic = node->declare_parameter(
    "camera_info_topic", std::string("camera_info"));

  camera_info_sub_ = node->create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(camera_info_mutex_);
      latest_camera_info_ = msg;
    });
}

void CameraAdapter::setCameraIntrinsics(double fx, double fy, double cx, double cy) {
  fx_ = fx;
  fy_ = fy;
  cx_ = cx;
  cy_ = cy;
}

void CameraAdapter::setDetectionThresholds(double conf_threshold, double nms_threshold) {
  conf_threshold_ = conf_threshold;
  nms_threshold_ = nms_threshold;
}

void CameraAdapter::processImage(const sensor_msgs::msg::Image& image) {
  try {
    cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8);
    cv::Mat cv_image = cv_ptr->image;

    std::vector<cv::Rect> detections;
    detectObjects(cv_image, detections);

    std::vector<DetectedObstacle> obstacles;

    {
      std::lock_guard<std::mutex> lock(camera_info_mutex_);
      if (latest_camera_info_) {
        detectionsToObstacles(detections, *latest_camera_info_, obstacles);
      }
    }

    transformToGlobalFrame(obstacles);
    updateObstacles(obstacles);

  } catch (const cv_bridge::Exception& ex) {
    RCLCPP_ERROR(node_->get_logger(), "cv_bridge exception: %s", ex.what());
  }
}

void CameraAdapter::detectObjects(const cv::Mat& image, std::vector<cv::Rect>& detections) {
  if (use_yolo_ && !net_.empty()) {
    cv::Mat blob;
    cv::dnn::blobFromImage(image, blob, 1.0 / 255.0, cv::Size(416, 416), cv::Scalar(0, 0, 0), true, false);

    net_.setInput(blob);
    std::vector<cv::Mat> outs;
    net_.forward(outs, net_.getUnconnectedOutLayersNames());

    std::vector<int> class_ids;
    std::vector<float> confidences;
    std::vector<cv::Rect> boxes;

    for (size_t i = 0; i < outs.size(); ++i) {
      float* data = (float*)outs[i].data;
      for (int j = 0; j < outs[i].rows; ++j, data += outs[i].cols) {
        cv::Mat scores = outs[i].row(j).colRange(5, outs[i].cols);
        cv::Point class_id_point;
        double confidence;
        cv::minMaxLoc(scores, 0, &confidence, 0, &class_id_point);

        if (confidence > conf_threshold_) {
          int center_x = static_cast<int>(data[0] * image.cols);
          int center_y = static_cast<int>(data[1] * image.rows);
          int width = static_cast<int>(data[2] * image.cols);
          int height = static_cast<int>(data[3] * image.rows);
          int left = center_x - width / 2;
          int top = center_y - height / 2;

          class_ids.push_back(class_id_point.x);
          confidences.push_back(static_cast<float>(confidence));
          boxes.push_back(cv::Rect(left, top, width, height));
        }
      }
    }

    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, confidences, conf_threshold_, nms_threshold_, indices);

    for (size_t i = 0; i < indices.size(); ++i) {
      detections.push_back(boxes[indices[i]]);
    }
  } else {
    cv::Mat gray;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

    cv::GaussianBlur(gray, gray, cv::Size(5, 5), 0);
    cv::Canny(gray, gray, 50, 150);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(gray, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    for (const auto& contour : contours) {
      cv::Rect bbox = cv::boundingRect(contour);
      if (bbox.area() > 500) {
        detections.push_back(bbox);
      }
    }
  }
}

void CameraAdapter::detectionsToObstacles(
  const std::vector<cv::Rect>& detections,
  const sensor_msgs::msg::CameraInfo& camera_info,
  std::vector<DetectedObstacle>& obstacles) {

  double fx = camera_info.k[0];
  double fy = camera_info.k[4];
  double cx = camera_info.k[2];
  double cy = camera_info.k[5];

  for (const auto& bbox : detections) {
    double center_u = bbox.x + bbox.width / 2.0;
    double center_v = bbox.y + bbox.height / 2.0;

    double min_depth = 1.0;
    double max_depth = 10.0;

    double depth = (min_depth + max_depth) / 2.0;

    DetectedObstacle obs;
    obs.x = depth * (center_u - cx) / fx;
    obs.y = depth * (center_v - cy) / fy;
    obs.z = depth;
    obs.vx = 0.0;
    obs.vy = 0.0;
    obs.vz = 0.0;
    obs.radius = depth * bbox.width / fx * 0.5;
    obs.timestamp = clock_.now();
    obs.id = obstacle_id_counter_++;

    obstacles.push_back(obs);
  }
}

void CameraAdapter::transformToGlobalFrame(std::vector<DetectedObstacle>& obstacles) {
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
