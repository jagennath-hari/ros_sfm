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
#include "sfm/reconstruction.hpp"
#include "sfm/msg/map_revision.hpp"
#include "sfm/srv/apply_pose_graph.hpp"
#include <future>
#include <optional>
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
  struct PendingObservation {
    Image::ConstSharedPtr rgb,depth; // Own CPU images backing cv_bridge views.
    std::string world_frame;
    sfm::ObservationRecord record;
    sfm::PreparedGeometry geometry;
  };
  std::optional<PendingObservation> pending_observation_;
  void finishObservation();
  rclcpp::TimerBase::SharedPtr fusion_timer_;
  bool cuda_geometry_{false};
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
  void saveScene(const sfm::Scene&,const std::string&);
  bool applyPoses(const nav_msgs::msg::Path&,std::string&);
  void pollReconstruction(bool finish=false);
  void launchReconstruction(bool immediate=false);
  void recordReplayMetrics(bool cancelled);
  std::shared_ptr<sfm::ReplayControl> replay_control_;
  sfm::ReplayProgress replay_totals_;
  uint64_t cancelled_reconstructions_{};
  double reconstruction_debounce_seconds_{.25};
  std::chrono::steady_clock::time_point reconstruction_not_before_{};
  void commitReconstruction(sfm::ReplayProduct);
  void advanceRevision(const std_msgs::msg::Header*source=nullptr);
  void publishRevision();
  void setTrajectory(const std::vector<sfm::TimedPose>&);
  std_msgs::msg::Header cloud_header_;
  rclcpp::TimerBase::SharedPtr cloud_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sfm::msg::MapGraph>::SharedPtr graph_pub_;
  nav_msgs::msg::Path path_;
  sfm::msg::MapGraph graph_;
  std::unique_ptr<sfm::VoxelMap> map_;
  sfm::FusionConfig fusion_config_;
  std::unique_ptr<sfm::ObservationGeometry> depth_consistency_;
  sfm::ReconstructionConfig reconstruction_config_;
  bool correction_enabled_{false},corrections_frozen_{false};std::string optimized_frame_,input_frame_,input_body_,correction_body_,correction_source_;
  std::unique_ptr<sfm::PoseCorrectionTracker> pose_tracker_;
  std::unique_ptr<sfm::ObservationJournal> journal_;
  sfm::PoseField applied_field_;
  sfm::RegionAliases region_aliases_;
  sfm::IdentityTransfer region_transfer_;
  sfm::ObjectTransfer object_transfer_;
  uint64_t correction_object_merges_{},correction_object_splits_{};
  std::vector<std::vector<uint32_t>> observation_regions_;
  std::future<sfm::ReplayProduct> reconstruction_;
  std::optional<sfm::ReplayProduct> ready_reconstruction_;
  nav_msgs::msg::Path::ConstSharedPtr pending_poses_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr optimized_sub_;
  rclcpp::Subscription<Odom>::SharedPtr correction_odom_sub_;
  rclcpp::Publisher<sfm::msg::MapRevision>::SharedPtr revision_pub_;
  rclcpp::Service<sfm::srv::ApplyPoseGraph>::SharedPtr apply_poses_service_;
  std::string reconstruction_error_,cache_error_;
  uint64_t map_revision_{},reconstruction_count_{},replayed_observations_{},correction_merges_{},correction_splits_{};
  uint64_t last_saved_revision_{std::numeric_limits<uint64_t>::max()};
  rclcpp::Publisher<sfm::msg::SceneGraph>::SharedPtr scene_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr scene_markers_pub_;
  std::unique_ptr<sfm::Segmentation> segmenter_;
  bool gpu_semantics_{false},gpu_depth_{false};
  size_t embedding_dimension_{512};std::string embedding_model_;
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
