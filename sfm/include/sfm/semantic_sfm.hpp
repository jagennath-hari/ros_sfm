#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include "sfm/mapping.hpp"
#include "sfm/segmentation.hpp"
#include "sfm/msg/map_graph.hpp"

namespace sfm {
using Image = sensor_msgs::msg::Image;
using Odom = nav_msgs::msg::Odometry;
using Policy = message_filters::sync_policies::ApproximateTime<Image, Image, Odom>;

class SemanticSfm : public rclcpp::Node {
public:
  explicit SemanticSfm(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~SemanticSfm() override;
  bool save();
private:
  void process(const Image::ConstSharedPtr &rgb, const Image::ConstSharedPtr &depth,
               const Odom::ConstSharedPtr &odom);
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  message_filters::Subscriber<Image> rgb_sub_, depth_sub_;
  message_filters::Subscriber<Odom> odom_sub_;
  std::shared_ptr<message_filters::Synchronizer<Policy>> sync_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sfm::msg::MapGraph>::SharedPtr graph_pub_;
  nav_msgs::msg::Path path_;
  sfm::msg::MapGraph graph_;
  std::unique_ptr<sfm::VoxelMap> map_;
  std::unique_ptr<sfm::Segmentation> segmenter_;
  int stride_, max_frames_;
  double min_depth_, max_depth_;
  int64_t processed_{0}, rejected_{0};
  std::string output_dir_;
  int64_t last_saved_frames_{-1};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;
};
}  // namespace sfm
