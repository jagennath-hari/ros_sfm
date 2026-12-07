#pragma once
#include <cmath>
#include <cstdint>
#include <map>
#include <unordered_map>
#include <array>
#include <algorithm>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <tuple>
#include <vector>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <pcl/point_cloud.h>
#include "sfm/point.hpp"

namespace sfm {
using Cloud = pcl::PointCloud<Point>;

inline float depthMeters(const cv::Mat &depth, int v, int u) {
  if (depth.type() == CV_32FC1) return depth.at<float>(v, u);
  if (depth.type() == CV_16UC1) return depth.at<uint16_t>(v, u) * 0.001f;
  throw std::invalid_argument("Depth must be 32FC1 metres or 16UC1 millimetres");
}

inline Cloud project(const cv::Mat &bgr, const cv::Mat &depth,
    const cv::Mat &labels, double fx, double fy, double cx, double cy,
    int stride, double min_depth, double max_depth, const Eigen::Isometry3d &pose,
    const cv::Mat &regions = cv::Mat(), std::vector<uint16_t> *observed_regions = nullptr,
    const cv::Mat &depth_weight=cv::Mat(),const cv::Mat &depth_source=cv::Mat(),
    const cv::Mat &depth_normals=cv::Mat(),std::vector<Eigen::Vector3f>*world_normals=nullptr) {
  if (bgr.type() != CV_8UC3 || bgr.size() != depth.size() ||
      labels.type() != CV_8UC1 || labels.size() != bgr.size()) {
    throw std::invalid_argument("RGB, registered depth and labels must have matching dimensions");
  }
  if (!std::isfinite(fx) || !std::isfinite(fy) || fx <= 0 || fy <= 0 ||
      !std::isfinite(cx) || !std::isfinite(cy) || stride < 1) {
    throw std::invalid_argument("Invalid intrinsics or pixel_stride");
  }
  if((!depth_weight.empty() && (depth_weight.type()!=CV_32FC1 || depth_weight.size()!=bgr.size())) ||
     (!depth_source.empty() && (depth_source.type()!=CV_8UC1 || depth_source.size()!=bgr.size())) ||
     (!depth_normals.empty() && (depth_normals.type()!=CV_32FC3 || depth_normals.size()!=bgr.size())))
    throw std::invalid_argument("Depth reliability/provenance dimensions must match RGB");
  Cloud cloud;
  if (observed_regions && (regions.type() != CV_16UC1 || regions.size() != bgr.size()))
    throw std::invalid_argument("Region image must match RGB dimensions");
  for (int v = 0; v < bgr.rows; v += stride) {
    for (int u = 0; u < bgr.cols; u += stride) {
      const float reliability=depth_weight.empty()?1.f:depth_weight.at<float>(v,u);
      if(!std::isfinite(reliability) || reliability<=0)continue;
      const double z = depthMeters(depth, v, u);
      if (!std::isfinite(z) || z <= 0 || z < min_depth || z > max_depth) continue;
      const Eigen::Vector3d p = pose * Eigen::Vector3d((u - cx) * z / fx, (v - cy) * z / fy, z);
      Point point;
      point.x = p.x(); point.y = p.y(); point.z = p.z();
      const auto color = bgr.at<cv::Vec3b>(v, u);
      point.b = color[0]; point.g = color[1]; point.r = color[2];
      point.label = labels.at<uint8_t>(v, u);
      point.depth_confidence=std::min(reliability,1.f);point.depth_source=depth_source.empty()?1:depth_source.at<uint8_t>(v,u);
      cloud.push_back(point);
      if (observed_regions) observed_regions->push_back(regions.at<uint16_t>(v, u));
      if(world_normals) {
        Eigen::Vector3f normal=Eigen::Vector3f::Zero();
        if(!depth_normals.empty()){auto n=depth_normals.at<cv::Vec3f>(v,u);normal=(pose.linear()*Eigen::Vector3d(n[0],n[1],n[2])).cast<float>();}
        world_normals->push_back(normal);
      }
    }
  }
  return cloud;
}

} // namespace sfm
#include "sfm/voxel_fusion.hpp"
