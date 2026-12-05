#pragma once
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <tuple>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace sfm {
using Point = pcl::PointXYZRGBL;
using Cloud = pcl::PointCloud<Point>;

inline float depthMeters(const cv::Mat &depth, int v, int u) {
  if (depth.type() == CV_32FC1) return depth.at<float>(v, u);
  if (depth.type() == CV_16UC1) return depth.at<uint16_t>(v, u) * 0.001f;
  throw std::invalid_argument("Depth must be 32FC1 metres or 16UC1 millimetres");
}

inline Cloud project(const cv::Mat &bgr, const cv::Mat &depth,
    const cv::Mat &labels, double fx, double fy, double cx, double cy,
    int stride, double min_depth, double max_depth, const Eigen::Isometry3d &pose) {
  if (bgr.type() != CV_8UC3 || bgr.size() != depth.size() ||
      labels.type() != CV_8UC1 || labels.size() != bgr.size()) {
    throw std::invalid_argument("RGB, registered depth and labels must have matching dimensions");
  }
  if (!std::isfinite(fx) || !std::isfinite(fy) || fx <= 0 || fy <= 0 ||
      !std::isfinite(cx) || !std::isfinite(cy) || stride < 1) {
    throw std::invalid_argument("Invalid intrinsics or pixel_stride");
  }
  Cloud cloud;
  for (int v = 0; v < bgr.rows; v += stride) {
    for (int u = 0; u < bgr.cols; u += stride) {
      const double z = depthMeters(depth, v, u);
      if (!std::isfinite(z) || z <= 0 || z < min_depth || z > max_depth) continue;
      const Eigen::Vector3d p = pose * Eigen::Vector3d((u - cx) * z / fx, (v - cy) * z / fy, z);
      Point point;
      point.x = p.x(); point.y = p.y(); point.z = p.z();
      const auto color = bgr.at<cv::Vec3b>(v, u);
      point.b = color[0]; point.g = color[1]; point.r = color[2];
      point.label = labels.at<uint8_t>(v, u);
      cloud.push_back(point);
    }
  }
  return cloud;
}

// Keep a complete observation per voxel. Class IDs are never averaged.
class VoxelMap {
public:
  VoxelMap(double leaf, size_t capacity) : leaf_(leaf), capacity_(capacity) {
    if (!std::isfinite(leaf) || leaf <= 0 || capacity == 0) {
      throw std::invalid_argument("leaf_size and max_voxels must be positive");
    }
  }
  void insert(const Cloud &cloud) {
    for (const auto &p : cloud) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      auto key = std::make_tuple(std::floor(p.x / leaf_), std::floor(p.y / leaf_),
                                std::floor(p.z / leaf_));
      auto it = points_.find(key);
      if (it != points_.end()) it->second = p;
      else if (points_.size() < capacity_) points_.emplace(key, p);
      else saturated_ = true;
    }
  }
  Cloud cloud() const {
    Cloud result;
    result.reserve(points_.size());
    for (const auto &entry : points_) result.push_back(entry.second);
    return result;
  }
  bool saturated() const { return saturated_; }
private:
  double leaf_;
  size_t capacity_;
  bool saturated_{false};
  std::map<std::tuple<double, double, double>, Point> points_;
};
}  // namespace sfm
