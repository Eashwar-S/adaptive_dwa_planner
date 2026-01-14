#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include "nav2_plugins/AdaptiveDWAController.hpp"

using namespace adaptive_dwa;

class Nav2ControllerTest : public ::testing::Test {
protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    
    node_ = rclcpp::Node::make_shared("test_controller_node");
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
    costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
      "local_costmap", "", true, tf_buffer_);
    
    controller_ = std::make_shared<AdaptiveDWAController>();
  }

  void TearDown() override {
    costmap_ros_.reset();
    controller_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::shared_ptr<AdaptiveDWAController> controller_;
};

TEST_F(Nav2ControllerTest, ControllerConstruction) {
  EXPECT_NE(controller_, nullptr);
}

TEST_F(Nav2ControllerTest, ConfigureController) {
  EXPECT_NO_THROW({
    controller_->configure(
      node_,
      "test_controller",
      tf_buffer_,
      costmap_ros_
    );
  });
}

TEST_F(Nav2ControllerTest, ActivateDeactivateController) {
  controller_->configure(
    node_,
    "test_controller",
    tf_buffer_,
    costmap_ros_
  );
  
  EXPECT_NO_THROW(controller_->activate());
  EXPECT_NO_THROW(controller_->deactivate());
}

TEST_F(Nav2ControllerTest, SetPlan) {
  controller_->configure(
    node_,
    "test_controller",
    tf_buffer_,
    costmap_ros_
  );
  
  nav_msgs::msg::Path plan;
  plan.header.stamp = node_->now();
  plan.header.frame_id = "map";
  
  for (int i = 0; i < 10; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = plan.header;
    pose.pose.position.x = i * 0.1;
    pose.pose.position.y = 0.0;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    plan.poses.push_back(pose);
  }
  
  EXPECT_NO_THROW(controller_->setPlan(plan));
}

TEST_F(Nav2ControllerTest, ComputeVelocityCommands) {
  controller_->configure(
    node_,
    "test_controller",
    tf_buffer_,
    costmap_ros_
  );
  controller_->activate();
  
  nav_msgs::msg::Path plan;
  plan.header.stamp = node_->now();
  plan.header.frame_id = "map";
  
  geometry_msgs::msg::PoseStamped pose;
  pose.header = plan.header;
  pose.pose.position.x = 0.0;
  pose.pose.position.y = 0.0;
  pose.pose.position.z = 0.0;
  pose.pose.orientation.w = 1.0;
  plan.poses.push_back(pose);
  
  controller_->setPlan(plan);
  
  geometry_msgs::msg::Twist velocity;
  velocity.linear.x = 0.0;
  velocity.angular.z = 0.0;
  
  auto cmd_stamped = controller_->computeVelocityCommands(pose, velocity, nullptr);
  
  EXPECT_GE(cmd_stamped.twist.linear.x, 0.0);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
