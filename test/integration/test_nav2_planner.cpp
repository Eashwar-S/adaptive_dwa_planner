#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <nav2_core/global_planner.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include "nav2_plugins/AdaptiveDWAPlanner.hpp"

using namespace adaptive_dwa;

class Nav2PlannerTest : public ::testing::Test {
protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    
    node_ = rclcpp::Node::make_shared("test_planner_node");
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    
    costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
      "global_costmap", "", true, tf_buffer_);
    
    planner_ = std::make_shared<AdaptiveDWAPlanner>();
  }

  void TearDown() override {
    costmap_ros_.reset();
    planner_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::shared_ptr<AdaptiveDWAPlanner> planner_;
};

TEST_F(Nav2PlannerTest, PlannerConstruction) {
  EXPECT_NE(planner_, nullptr);
}

TEST_F(Nav2PlannerTest, ConfigurePlanner) {
  EXPECT_NO_THROW({
    planner_->configure(
      node_,
      "test_planner",
      tf_buffer_,
      costmap_ros_
    );
  });
}

TEST_F(Nav2PlannerTest, ActivateDeactivatePlanner) {
  planner_->configure(
    node_,
    "test_planner",
    tf_buffer_,
    costmap_ros_
  );
  
  EXPECT_NO_THROW(planner_->activate());
  EXPECT_NO_THROW(planner_->deactivate());
}

TEST_F(Nav2PlannerTest, CreatePlan) {
  planner_->configure(
    node_,
    "test_planner",
    tf_buffer_,
    costmap_ros_
  );
  planner_->activate();
  
  geometry_msgs::msg::PoseStamped start;
  start.header.frame_id = "map";
  start.header.stamp = node_->now();
  start.pose.position.x = 0.0;
  start.pose.position.y = 0.0;
  start.pose.position.z = 0.0;
  start.pose.orientation.w = 1.0;
  
  geometry_msgs::msg::PoseStamped goal;
  goal.header = start.header;
  goal.pose.position.x = 2.0;
  goal.pose.position.y = 2.0;
  goal.pose.position.z = 0.0;
  goal.pose.orientation.w = 1.0;
  
  auto plan = planner_->createPlan(start, goal);
  
  EXPECT_GT(plan.poses.size(), 1);
  EXPECT_EQ(plan.header.frame_id, "map");
}

TEST_F(Nav2PlannerTest, InvalidGoal) {
  planner_->configure(
    node_,
    "test_planner",
    tf_buffer_,
    costmap_ros_
  );
  planner_->activate();
  
  geometry_msgs::msg::PoseStamped start;
  start.header.frame_id = "map";
  start.header.stamp = node_->now();
  start.pose.position.x = 0.0;
  start.pose.position.y = 0.0;
  start.pose.position.z = 0.0;
  start.pose.orientation.w = 1.0;
  
  geometry_msgs::msg::PoseStamped goal;
  goal.header = start.header;
  goal.pose.position.x = 1000.0;
  goal.pose.position.y = 1000.0;
  goal.pose.position.z = 0.0;
  goal.pose.orientation.w = 1.0;
  
  EXPECT_THROW(planner_->createPlan(start, goal), nav2_core::PlannerException);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
