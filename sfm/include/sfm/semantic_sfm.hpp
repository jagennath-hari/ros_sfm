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
#include "sfm/msg/scene_graph.hpp"
#include "sfm/depth_consistency.hpp"
#include <visualization_msgs/msg/marker_array.hpp>
#ifdef SFM_WITH_TENSORRT
#include <message_filters/simple_filter.h>
#include "sfm_perception/frame.hpp"
#include "sfm_perception/depth.hpp"
#endif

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
  void publishCloud();
  void publishScene(const sfm::Scene&);
  void saveScene(const sfm::Scene&);
  std_msgs::msg::Header cloud_header_;
  rclcpp::TimerBase::SharedPtr cloud_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sfm::msg::MapGraph>::SharedPtr graph_pub_;
  nav_msgs::msg::Path path_;
  sfm::msg::MapGraph graph_;
  std::unique_ptr<sfm::VoxelMap> map_;
  sfm::FusionConfig fusion_config_;
  std::unique_ptr<sfm::DepthConsistency> depth_consistency_;
  rclcpp::Publisher<sfm::msg::SceneGraph>::SharedPtr scene_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr scene_markers_pub_;
  std::unique_ptr<sfm::Segmentation> segmenter_;
  bool gpu_semantics_{false},gpu_depth_{false};
  uint64_t feature_rows_{0};
  std::vector<std::string> class_names_;
  rclcpp::Publisher<Image>::SharedPtr labels_pub_, overlay_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr progress_pub_;
#ifdef SFM_WITH_TENSORRT
  struct ReadyImages : message_filters::SimpleFilter<Image> {
    void add(const Image::ConstSharedPtr &message) { signalMessage(message); }
  } ready_images_,ready_depth_;
  rclcpp::Subscription<sfm_perception::Frame>::SharedPtr semantic_sub_;
  rclcpp::Subscription<sfm_perception::DepthFrame>::SharedPtr depth_gpu_sub_;
  std::map<int64_t,std::shared_ptr<const sfm_perception::DepthFrame>> depth_frames_;
  std::map<int64_t, std::shared_ptr<const sfm_perception::Frame>> semantic_frames_;
#endif
  int stride_, max_frames_;
  double min_depth_, max_depth_;
  int64_t processed_{0}, rejected_{0};
  std::string output_dir_;
  int64_t last_saved_frames_{-1};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;
};
}  // namespace sfm
