#include <gtest/gtest.h>
#include "sfm/semantic_sfm.hpp"
#include <chrono>
#include <cstring>
#include <thread>

TEST(Component, UsesIntraProcessRgbdSubscriptionsAndPublishesMap) {
  rclcpp::init(0, nullptr);
  struct Shutdown { ~Shutdown() { rclcpp::shutdown(); } } shutdown;
  auto options = rclcpp::NodeOptions().use_intra_process_comms(true);
  options.parameter_overrides({rclcpp::Parameter("pixel_stride", 1),
                              rclcpp::Parameter("leaf_size", 0.001)});
  auto mapper = std::make_shared<sfm::SemanticSfm>(options);
  auto source = std::make_shared<rclcpp::Node>("intra_process_source",
                                             rclcpp::NodeOptions().use_intra_process_comms(true));
  auto sink = std::make_shared<rclcpp::Node>("intra_process_sink",
                                           rclcpp::NodeOptions().use_intra_process_comms(true));
  auto rgb_pub = source->create_publisher<sensor_msgs::msg::Image>("rgb/image", rclcpp::SensorDataQoS());
  auto depth_pub = source->create_publisher<sensor_msgs::msg::Image>("depth/image", rclcpp::SensorDataQoS());
  auto info_pub = source->create_publisher<sensor_msgs::msg::CameraInfo>("camera_info", rclcpp::SensorDataQoS());
  auto odom_pub = source->create_publisher<nav_msgs::msg::Odometry>("odometry", rclcpp::SensorDataQoS());
  sensor_msgs::msg::PointCloud2::ConstSharedPtr received;
  auto sub = sink->create_subscription<sensor_msgs::msg::PointCloud2>("sfm/cloud",
    rclcpp::QoS(1).reliable().transient_local(),
    [&received](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { received = msg; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(source); executor.add_node(mapper); executor.add_node(sink);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!received && std::chrono::steady_clock::now() < deadline) {
    auto info = std::make_unique<sensor_msgs::msg::CameraInfo>();
    info->header.stamp = source->now(); info->header.frame_id = "optical";
    info->width = info->height = 2;
    info->p = {100, 0, 0, 0, 0, 100, 0, 0, 0, 0, 1, 0};
    auto rgb = std::make_unique<sensor_msgs::msg::Image>();
    rgb->header = info->header; rgb->width = rgb->height = 2;
    rgb->encoding = "bgr8"; rgb->step = 6;
    rgb->data = {0, 0, 255, 0, 0, 255, 0, 0, 255, 0, 0, 255};
    auto depth = std::make_unique<sensor_msgs::msg::Image>();
    depth->header = info->header; depth->width = depth->height = 2;
    depth->encoding = "32FC1"; depth->step = 8; depth->data.resize(16);
    float distances[] = {2, 2, 2, 2};
    std::memcpy(depth->data.data(), distances, sizeof(distances));
    auto odom = std::make_unique<nav_msgs::msg::Odometry>();
    odom->header.stamp = info->header.stamp; odom->header.frame_id = "world";
    odom->child_frame_id = "optical";
    odom->pose.pose.orientation.w = 1;
    info_pub->publish(std::move(info));
    rgb_pub->publish(std::move(rgb)); depth_pub->publish(std::move(depth));
    odom_pub->publish(std::move(odom));
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_NE(received, nullptr);
  EXPECT_EQ(received->header.frame_id, "world");
  EXPECT_EQ(received->width * received->height, 4u);
  EXPECT_EQ(rgb_pub->get_intra_process_subscription_count(), 1u);
  EXPECT_EQ(depth_pub->get_intra_process_subscription_count(), 1u);
  EXPECT_EQ(info_pub->get_intra_process_subscription_count(), 1u);
  EXPECT_EQ(odom_pub->get_intra_process_subscription_count(), 1u);
}
