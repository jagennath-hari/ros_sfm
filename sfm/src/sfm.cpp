#include "sfm/semantic_sfm.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <cv_bridge/cv_bridge.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp_components/register_node_macro.hpp>

namespace sfm {
SemanticSfm::SemanticSfm(const rclcpp::NodeOptions &options)
    : Node("structure_from_motion", options),
      buffer_(get_clock()), listener_(buffer_, this, false) {
    const auto rgb = declare_parameter<std::string>("rgb_topic", "rgb/image");
    const auto depth = declare_parameter<std::string>("depth_topic", "depth/image");
    const auto info = declare_parameter<std::string>("camera_topic", "camera_info");
    const auto odom = declare_parameter<std::string>("odom_topic", "odometry");
    const auto model = declare_parameter<std::string>("model_path", "");
    const auto device = declare_parameter<std::string>("device", "cpu");
    const double leaf = declare_parameter<double>("leaf_size", 0.1);
    const int capacity = declare_parameter<int>("max_voxels", 1000000);
    stride_ = declare_parameter<int>("pixel_stride", 4);
    min_depth_ = declare_parameter<double>("min_depth", 0.1);
    max_depth_ = declare_parameter<double>("max_depth", 30.0);
    const int queue = declare_parameter<int>("sync_queue_size", 30);
    const double slop = declare_parameter<double>("sync_slop", 0.05);
    max_frames_ = declare_parameter<int>("max_frames", 100000);
    output_dir_ = declare_parameter<std::string>("output_dir", "");
    if (capacity < 1 || stride_ < 1 || queue < 1 || max_frames_ < 1 ||
        !std::isfinite(slop) || slop <= 0 || !std::isfinite(min_depth_) ||
        !std::isfinite(max_depth_) || min_depth_ < 0 || max_depth_ <= min_depth_) {
      throw std::invalid_argument("Invalid map, depth, frame or synchronization parameters");
    }
    map_ = std::make_unique<sfm::VoxelMap>(leaf, capacity);
    if (!model.empty()) segmenter_ = std::make_unique<sfm::Segmentation>(model, device);
    else RCLCPP_WARN(get_logger(), "No model_path: RGB geometry baseline; every label is 0 (unclassified)");
    if (!output_dir_.empty()) {
      // Refuse to overwrite an earlier run.
      if (!std::filesystem::create_directories(output_dir_)) {
        throw std::runtime_error("output_dir already exists; choose a fresh run directory");
      }
    }
    const auto output_qos = rclcpp::QoS(1).reliable().transient_local();
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("sfm/cloud", output_qos);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("sfm/trajectory", output_qos);
    graph_pub_ = create_publisher<sfm::msg::MapGraph>("sfm/MapGraph", output_qos);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(info, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { info_ = msg; });
    rgb_sub_.subscribe(this, rgb, rmw_qos_profile_sensor_data);
    depth_sub_.subscribe(this, depth, rmw_qos_profile_sensor_data);
    odom_sub_.subscribe(this, odom, rmw_qos_profile_sensor_data);
    sync_ = std::make_shared<message_filters::Synchronizer<Policy>>(Policy(queue), rgb_sub_, depth_sub_, odom_sub_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(slop));
    sync_->registerCallback(std::bind(&SemanticSfm::process, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    save_service_ = create_service<std_srvs::srv::Trigger>("sfm/save_map",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = save();
        response->message = response->success ? "Map exported" : "Map export failed";
      });
    RCLCPP_INFO(get_logger(), "Waiting for RGB, registered depth, CameraInfo, odometry and calibrated TF");
  }

SemanticSfm::~SemanticSfm() { save(); }

bool SemanticSfm::save() {
    if (output_dir_.empty() || last_saved_frames_ == processed_) return true;
    try {
      if (processed_ == 0) throw std::runtime_error("No valid frames processed; no map to export");
      if (pcl::io::savePCDFileBinary(output_dir_ + "/map.pcd", map_->cloud()) != 0) {
        throw std::runtime_error("PCD export failed");
      }
      std::ofstream trajectory(output_dir_ + "/trajectory.tum");
      trajectory << std::fixed << std::setprecision(9);
      for (const auto &p : path_.poses) {
        const auto &t = p.pose.position;
        const auto &q = p.pose.orientation;
        trajectory << rclcpp::Time(p.header.stamp).seconds() << ' '
          << t.x << ' ' << t.y << ' ' << t.z << ' '
          << q.x << ' ' << q.y << ' ' << q.z << ' ' << q.w << '\n';
      }
      trajectory.close();
      if (!trajectory) throw std::runtime_error("Trajectory export failed");
      std::ofstream report(output_dir_ + "/run.json");
      report << "{\n  \"processed_frames\": " << processed_
        << ",\n  \"rejected_frames\": " << rejected_
        << ",\n  \"map_points\": " << map_->cloud().size()
        << ",\n  \"voxel_capacity_reached\": " << (map_->saturated() ? "true" : "false")
        << ",\n  \"intra_process_enabled\": " << (get_node_options().use_intra_process_comms() ? "true" : "false")
        << ",\n  \"segmentation_enabled\": " << (segmenter_ ? "true" : "false") << "\n}\n";
      report.close();
      if (!report) throw std::runtime_error("Report export failed");
      last_saved_frames_ = processed_;
      RCLCPP_INFO(get_logger(), "Saved map, camera trajectory and run counts to %s", output_dir_.c_str());
      return true;
    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(), "Export failed: %s", e.what());
      return false;
    }
  }

void SemanticSfm::process(const Image::ConstSharedPtr &rgb, const Image::ConstSharedPtr &depth,
               const Odom::ConstSharedPtr &odom) {
    try {
      if (processed_ >= max_frames_) throw std::runtime_error("max_frames reached; stop playback and export");
      if (!info_) throw std::runtime_error("Waiting for CameraInfo");
      if (rgb->header.frame_id.empty() || odom->child_frame_id.empty() || odom->header.frame_id.empty()) {
        throw std::runtime_error("RGB and odometry must name their coordinate frames");
      }
      if (depth->header.frame_id != rgb->header.frame_id || info_->header.frame_id != rgb->header.frame_id ||
          info_->width != rgb->width || info_->height != rgb->height) {
        throw std::runtime_error("Depth and CameraInfo must be registered to the RGB optical frame and dimensions");
      }
      if (!path_.header.frame_id.empty() && path_.header.frame_id != odom->header.frame_id) {
        throw std::runtime_error("Odometry world frame changed during a run");
      }
      if (!path_.poses.empty() && rclcpp::Time(rgb->header.stamp) <= rclcpp::Time(path_.poses.back().header.stamp)) {
        throw std::runtime_error("Non-increasing RGB timestamp; restart mapper for bag replay");
      }
      if (depth->encoding != "32FC1" && depth->encoding != "16UC1") {
        throw std::runtime_error("Depth encoding must be 32FC1 or 16UC1");
      }
      const auto &o = odom->pose.pose;
      Eigen::Quaterniond q(o.orientation.w, o.orientation.x, o.orientation.y, o.orientation.z);
      Eigen::Vector3d t(o.position.x, o.position.y, o.position.z);
      if (!q.coeffs().allFinite() || q.norm() < 1e-8 || !t.allFinite()) {
        throw std::runtime_error("Invalid odometry pose");
      }
      Eigen::Isometry3d world_from_body = Eigen::Isometry3d::Identity();
      world_from_body.linear() = q.normalized().toRotationMatrix();
      world_from_body.translation() = t;
      Eigen::Isometry3d body_from_camera = Eigen::Isometry3d::Identity();
      if (odom->child_frame_id != rgb->header.frame_id) {
        body_from_camera = tf2::transformToEigen(buffer_.lookupTransform(
          odom->child_frame_id, rgb->header.frame_id, rclcpp::Time(rgb->header.stamp)));
      }
      const Eigen::Isometry3d pose = world_from_body * body_from_camera;
      auto color = cv_bridge::toCvShare(rgb, "bgr8");
      auto depth_cv = cv_bridge::toCvShare(depth);
      cv::Mat labels = segmenter_ ? segmenter_->predict(color->image) :
        cv::Mat::zeros(color->image.size(), CV_8UC1);
      // Rectified pinhole images are required. P includes rectified focal lengths/principal point.
      const auto &p = info_->p;
      auto local = sfm::project(color->image, depth_cv->image, labels,
        p[0], p[5], p[2], p[6], stride_, min_depth_, max_depth_, pose);
      if (local.empty()) throw std::runtime_error("No valid depth samples in frame");
      map_->insert(local);
      auto cloud = std::make_unique<sensor_msgs::msg::PointCloud2>();
      pcl::toROSMsg(map_->cloud(), *cloud);
      cloud->header = rgb->header;
      cloud->header.frame_id = odom->header.frame_id;
      geometry_msgs::msg::PoseStamped camera_pose;
      camera_pose.header = cloud->header;
      camera_pose.pose.position.x = pose.translation().x();
      camera_pose.pose.position.y = pose.translation().y();
      camera_pose.pose.position.z = pose.translation().z();
      Eigen::Quaterniond cq(pose.linear());
      camera_pose.pose.orientation.x = cq.x(); camera_pose.pose.orientation.y = cq.y();
      camera_pose.pose.orientation.z = cq.z(); camera_pose.pose.orientation.w = cq.w();
      path_.header = camera_pose.header;
      path_.poses.push_back(camera_pose);
      path_pub_->publish(path_);
      graph_.header = camera_pose.header;
      graph_.map_to_odom.rotation.w = 1.0;
      graph_.poses_id.push_back(static_cast<int32_t>(processed_));
      graph_.poses.push_back(camera_pose.pose);
      graph_pub_->publish(graph_);
      cloud_pub_->publish(std::move(cloud));
      ++processed_;
      if (map_->saturated()) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Voxel capacity reached; new spatial cells are being omitted");
    } catch (const std::exception &e) {
      ++rejected_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Frame rejected: %s", e.what());
    }
  }
}  // namespace sfm

RCLCPP_COMPONENTS_REGISTER_NODE(sfm::SemanticSfm)
