#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/exact_time.h>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.hpp>

namespace sfm_adapters {
using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
using Compressed = sensor_msgs::msg::CompressedImage;
using Sync = message_filters::sync_policies::ExactTime<Cloud, Odom>;

class LidarRgbd : public rclcpp::Node {
public:
  explicit LidarRgbd(const rclcpp::NodeOptions &options)
    : Node("lidar_rgbd", options), buffer_(get_clock()), listener_(buffer_, this, false) {
    const auto rgb_topic = declare_parameter<std::string>("compressed_topic", "camera/compressed");
    const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "lidar/deskewed");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "odometry");
    frame_ = declare_parameter<std::string>("optical_frame", "camera_optical");
    const auto intrinsics = declare_parameter<std::vector<double>>("intrinsics");
    const auto distortion = declare_parameter<std::vector<double>>("distortion");
    source_width_ = declare_parameter<int>("source_width");
    source_height_ = declare_parameter<int>("source_height");
    width_ = declare_parameter<int>("width", 800);
    height_ = declare_parameter<int>("height", 600);
    max_image_age_ = declare_parameter<double>("max_image_age", 0.08);
    time_offset_ = declare_parameter<double>("camera_time_offset", 0.0);
    max_pose_gap_ = declare_parameter<double>("max_pose_gap", 0.25);
    max_images_ = declare_parameter<int>("image_buffer_size", 200);
    frame_stride_ = declare_parameter<int>("frame_stride", 2);
    max_depth_ = declare_parameter<double>("max_depth", 30.0);
    if (intrinsics.size() != 4 || distortion.size() != 4 || source_width_ <= 0 ||
        source_height_ <= 0 || width_ <= 0 || height_ <= 0 || max_images_ <= 0 ||
        frame_stride_ <= 0 || frame_.empty() || !std::isfinite(max_image_age_) ||
        !std::isfinite(time_offset_) || !std::isfinite(max_pose_gap_) ||
        !std::isfinite(max_depth_) || max_image_age_ <= 0 || max_pose_gap_ <= 0 || max_depth_ <= 0) {
      throw std::invalid_argument("Invalid camera, buffering, timing or projection parameters");
    }
    for (double value : intrinsics) if (!std::isfinite(value)) throw std::invalid_argument("Invalid intrinsics");
    for (double value : distortion) if (!std::isfinite(value)) throw std::invalid_argument("Invalid distortion");
    if (intrinsics[0] <= 0 || intrinsics[1] <= 0) throw std::invalid_argument("Focal lengths must be positive");
    cv::Mat k = (cv::Mat_<double>(3,3) << intrinsics[0], 0, intrinsics[2],
      0, intrinsics[1], intrinsics[3], 0, 0, 1);
    cv::Mat d(1, 4, CV_64F);
    for (int i = 0; i < 4; ++i) d.at<double>(0, i) = distortion[i];
    rect_k_ = k.clone();
    rect_k_.row(0) *= static_cast<double>(width_) / source_width_;
    rect_k_.row(1) *= static_cast<double>(height_) / source_height_;
    cv::initUndistortRectifyMap(k, d, cv::Mat::eye(3,3,CV_64F), rect_k_,
      cv::Size(width_, height_), CV_32FC1, map_x_, map_y_);
    const auto qos = rclcpp::SensorDataQoS().keep_last(20);
    rgb_pub_ = create_publisher<sensor_msgs::msg::Image>("rgb/image", qos);
    depth_pub_ = create_publisher<sensor_msgs::msg::Image>("depth/image", qos);
    alignment_pub_ = create_publisher<sensor_msgs::msg::Image>("depth/overlay", qos);
    info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("camera_info", qos);
    odom_pub_ = create_publisher<Odom>("camera_odometry", qos);
    image_sub_ = create_subscription<Compressed>(rgb_topic, qos,
      [this](Compressed::ConstSharedPtr message) {
        images_.push_back(message);
        while (static_cast<int>(images_.size()) > max_images_) images_.pop_front();
      });
    cloud_sub_.subscribe(this, cloud_topic, rmw_qos_profile_sensor_data);
    odom_sub_.subscribe(this, odom_topic, rmw_qos_profile_sensor_data);
    sync_ = std::make_shared<message_filters::Synchronizer<Sync>>(Sync(50), cloud_sub_, odom_sub_);
    sync_->registerCallback(std::bind(&LidarRgbd::process, this, std::placeholders::_1, std::placeholders::_2));
    RCLCPP_INFO(get_logger(), "Waiting for compressed images and matching deskewed scan/pose pairs");
  }
private:
  static Eigen::Isometry3d pose(const Odom &odom) {
    const auto &p = odom.pose.pose;
    Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
    Eigen::Vector3d t(p.position.x, p.position.y, p.position.z);
    if (!q.coeffs().allFinite() || q.norm() < 1e-8 || !t.allFinite()) throw std::runtime_error("Invalid pose");
    Eigen::Isometry3d value = Eigen::Isometry3d::Identity();
    value.linear() = q.normalized().toRotationMatrix(); value.translation() = t;
    return value;
  }
  int64_t image_stamp(const Compressed &image) const {
    return rclcpp::Time(image.header.stamp).nanoseconds() + static_cast<int64_t>(time_offset_ * 1e9);
  }
  void process(Cloud::ConstSharedPtr cloud, Odom::ConstSharedPtr odom) {
    try {
      if (!poses_.empty() && (odom->header.frame_id != poses_.back()->header.frame_id ||
          odom->child_frame_id != poses_.back()->child_frame_id ||
          rclcpp::Time(odom->header.stamp) <= rclcpp::Time(poses_.back()->header.stamp))) {
        throw std::runtime_error("Pose frames changed or time moved backwards; restart the pipeline");
      }
      poses_.push_back(odom);
      while (poses_.size() > 200) poses_.pop_front();
      if (++scans_ % frame_stride_ != 0 || poses_.size() < 2) return;
      const int64_t stamp = rclcpp::Time(odom->header.stamp).nanoseconds();
      Compressed::ConstSharedPtr image;
      int64_t chosen_stamp = 0;
      // A preceding image can be bracketed by already available odometry.
      for (const auto &candidate : images_) {
        const int64_t time = image_stamp(*candidate);
        if (time <= stamp && time > chosen_stamp && time > last_image_stamp_) {
          image = candidate; chosen_stamp = time;
        }
      }
      if (!image || (stamp - chosen_stamp) * 1e-9 > max_image_age_) return;
      auto hi = std::lower_bound(poses_.begin(), poses_.end(), chosen_stamp,
        [](const Odom::ConstSharedPtr &value, int64_t target) {
          return rclcpp::Time(value->header.stamp).nanoseconds() < target;
        });
      if (hi == poses_.end() || hi == poses_.begin()) return;
      const auto &before = *std::prev(hi);
      const auto &after = *hi;
      const int64_t ta = rclcpp::Time(before->header.stamp).nanoseconds();
      const int64_t tb = rclcpp::Time(after->header.stamp).nanoseconds();
      if ((tb-ta)*1e-9 > max_pose_gap_ || tb <= ta) return;
      const double alpha = static_cast<double>(chosen_stamp-ta)/(tb-ta);
      const Eigen::Isometry3d a = pose(*before), b = pose(*after);
      Eigen::Isometry3d image_pose = Eigen::Isometry3d::Identity();
      const Eigen::Quaterniond rotation = Eigen::Quaterniond(a.linear()).slerp(alpha, Eigen::Quaterniond(b.linear()));
      image_pose.linear() = rotation.toRotationMatrix();
      image_pose.translation() = (1-alpha)*a.translation() + alpha*b.translation();
      const auto time = rclcpp::Time(chosen_stamp, get_clock()->get_clock_type());
      const Eigen::Isometry3d camera_from_body = tf2::transformToEigen(buffer_.lookupTransform(
        frame_, odom->child_frame_id, time));
      const Eigen::Isometry3d body_from_cloud = tf2::transformToEigen(buffer_.lookupTransform(
        odom->child_frame_id, cloud->header.frame_id, time));
      const Eigen::Isometry3d camera_from_cloud = camera_from_body * image_pose.inverse() * pose(*odom) * body_from_cloud;
      cv::Mat encoded(1, static_cast<int>(image->data.size()), CV_8UC1,
                      const_cast<uint8_t *>(image->data.data()));
      cv::Mat raw = cv::imdecode(encoded, cv::IMREAD_COLOR), rgb;
      if (raw.empty() || raw.cols != source_width_ || raw.rows != source_height_) {
        throw std::runtime_error("Decoded image dimensions do not match calibration");
      }
      cv::remap(raw, rgb, map_x_, map_y_, cv::INTER_LINEAR);
      cv::Mat depth = cv::Mat::zeros(height_, width_, CV_32FC1);
      for (const auto &name : {"x", "y", "z"}) {
        auto field = std::find_if(cloud->fields.begin(), cloud->fields.end(),
          [&name](const auto &f) { return f.name == name; });
        if (field == cloud->fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32) {
          throw std::runtime_error("Deskewed PointCloud2 must expose float32 x/y/z");
        }
      }
      sensor_msgs::PointCloud2ConstIterator<float> x(*cloud, "x"), y(*cloud, "y"), z(*cloud, "z");
      const double fx=rect_k_.at<double>(0,0), fy=rect_k_.at<double>(1,1);
      const double cx=rect_k_.at<double>(0,2), cy=rect_k_.at<double>(1,2);
      for (; x != x.end(); ++x, ++y, ++z) {
        const Eigen::Vector3d p = camera_from_cloud * Eigen::Vector3d(*x, *y, *z);
        if (!p.allFinite() || p.z() <= 0.1 || p.z() > max_depth_) continue;
        const double u = fx*p.x()/p.z()+cx, v = fy*p.y()/p.z()+cy;
        if (u < 0 || v < 0 || u >= width_-0.5 || v >= height_-0.5) continue;
        float &value = depth.at<float>(static_cast<int>(std::lround(v)), static_cast<int>(std::lround(u)));
        if (value == 0 || p.z() < value) value = static_cast<float>(p.z());
      }
      std_msgs::msg::Header header;
      header.stamp = time; header.frame_id = frame_;
      auto info = std::make_unique<sensor_msgs::msg::CameraInfo>();
      info->header=header; info->width=width_; info->height=height_; info->distortion_model="plumb_bob";
      info->d = {0.,0.,0.,0.,0.}; info->r = {1.,0.,0.,0.,1.,0.,0.,0.,1.};
      info->k = {fx,0.,cx,0.,fy,cy,0.,0.,1.};
      info->p = {fx,0.,cx,0.,0.,fy,cy,0.,0.,0.,1.,0.};
      auto aligned_odom = std::make_unique<Odom>(*odom);
      aligned_odom->header.stamp=time;
      auto &p = aligned_odom->pose.pose;
      p.position.x=image_pose.translation().x(); p.position.y=image_pose.translation().y(); p.position.z=image_pose.translation().z();
      p.orientation.x=rotation.x(); p.orientation.y=rotation.y(); p.orientation.z=rotation.z(); p.orientation.w=rotation.w();
      info_pub_->publish(std::move(info));
      auto rgb_message = std::make_unique<sensor_msgs::msg::Image>();
      auto depth_message = std::make_unique<sensor_msgs::msg::Image>();
      cv_bridge::CvImage(header, "bgr8", rgb).toImageMsg(*rgb_message);
      cv_bridge::CvImage(header, "32FC1", depth).toImageMsg(*depth_message);
      if (alignment_pub_->get_subscription_count()) {
        cv::Mat overlay = rgb.clone();
        for (int v=0; v<height_; ++v) for (int u=0; u<width_; ++u) {
          const float z=depth.at<float>(v,u);
          if (z>0) cv::circle(overlay, cv::Point(u,v), 1,
            cv::Scalar(255.f*(1-z/max_depth_), 64, 255.f*z/max_depth_), -1);
        }
        alignment_pub_->publish(*cv_bridge::CvImage(header, "bgr8", overlay).toImageMsg());
      }
      rgb_pub_->publish(std::move(rgb_message));
      depth_pub_->publish(std::move(depth_message));
      odom_pub_->publish(std::move(aligned_odom));
      last_image_stamp_ = chosen_stamp;
      while (!images_.empty() && image_stamp(*images_.front()) <= chosen_stamp) images_.pop_front();
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Published registered RGB-D at %.3f", chosen_stamp*1e-9);
    } catch (const std::exception &error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Projection skipped: %s", error.what());
    }
  }
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  message_filters::Subscriber<Cloud> cloud_sub_;
  message_filters::Subscriber<Odom> odom_sub_;
  std::shared_ptr<message_filters::Synchronizer<Sync>> sync_;
  rclcpp::Subscription<Compressed>::SharedPtr image_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_pub_, depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr alignment_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  rclcpp::Publisher<Odom>::SharedPtr odom_pub_;
  std::deque<Compressed::ConstSharedPtr> images_;
  std::deque<Odom::ConstSharedPtr> poses_;
  cv::Mat rect_k_, map_x_, map_y_;
  std::string frame_;
  int width_, height_, source_width_, source_height_, max_images_, frame_stride_;
  double max_image_age_, time_offset_, max_pose_gap_, max_depth_;
  int64_t last_image_stamp_{0}, scans_{0};
};
}
RCLCPP_COMPONENTS_REGISTER_NODE(sfm_adapters::LidarRgbd)
