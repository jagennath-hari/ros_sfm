#include <gtest/gtest.h>
#include "sfm/mapping.hpp"
#include <limits>

TEST(Projection, DepthUnitsOpticalAxesAndExtrinsics) {
  cv::Mat bgr(2, 2, CV_8UC3, cv::Scalar(10, 20, 30));
  cv::Mat labels(2, 2, CV_8UC1, cv::Scalar(7));
  cv::Mat metres(2, 2, CV_32FC1, cv::Scalar(2));
  cv::Mat millimetres(2, 2, CV_16UC1, cv::Scalar(2000));
  auto pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(10, 20, 30);
  pose.linear() = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  auto a = sfm::project(bgr, metres, labels, 2, 2, 0, 0, 1, 0.1, 5, pose);
  auto b = sfm::project(bgr, millimetres, labels, 2, 2, 0, 0, 1, 0.1, 5, pose);
  ASSERT_EQ(a.size(), 4u);
  ASSERT_EQ(b.size(), a.size());
  EXPECT_FLOAT_EQ(a[1].x, 10);
  EXPECT_FLOAT_EQ(a[1].y, 21);
  EXPECT_FLOAT_EQ(a[1].z, 32);
  for (size_t i = 0; i < a.size(); ++i) {
    EXPECT_FLOAT_EQ(a[i].x, b[i].x);
    EXPECT_FLOAT_EQ(a[i].z, b[i].z);
    EXPECT_EQ(a[i].label, 7u);
    EXPECT_EQ(a[i].r, 30);
    EXPECT_EQ(a[i].b, 10);
  }
}

TEST(Projection, RejectsInvalidDepthAndDimensions) {
  cv::Mat bgr(2, 2, CV_8UC3, cv::Scalar(0));
  cv::Mat labels(2, 2, CV_8UC1, cv::Scalar(0));
  cv::Mat depth(2, 2, CV_32FC1);
  depth.at<float>(0, 0) = std::numeric_limits<float>::quiet_NaN();
  depth.at<float>(0, 1) = std::numeric_limits<float>::infinity();
  depth.at<float>(1, 0) = -1;
  depth.at<float>(1, 1) = 100;
  auto pose = Eigen::Isometry3d::Identity();
  EXPECT_TRUE(sfm::project(bgr, depth, labels, 2, 2, 0, 0, 1, 0.1, 5, pose).empty());
  EXPECT_THROW(sfm::project(bgr, depth, labels, 0, 2, 0, 0, 1, 0.1, 5, pose), std::invalid_argument);
  EXPECT_THROW(sfm::project(bgr, depth, cv::Mat(), 2, 2, 0, 0, 1, 0.1, 5, pose), std::invalid_argument);
  EXPECT_THROW(sfm::depthMeters(bgr, 0, 0), std::invalid_argument);
}

TEST(Voxels, DeduplicatesAndPreservesLabelsWithCapacityBound) {
  sfm::VoxelMap map(1.0, 2);
  sfm::Cloud cloud;
  sfm::Point point;
  point.x = -0.1; point.y = 0; point.z = 0; point.label = 2;
  cloud.push_back(point);
  point.x = -0.2; point.label = 8;
  cloud.push_back(point);
  point.x = 0.1; point.label = 3;
  cloud.push_back(point);
  point.x = 2.1;
  cloud.push_back(point);
  map.insert(cloud);
  auto out = map.cloud();
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0].label, 8u);
  EXPECT_EQ(out[1].label, 3u);
  EXPECT_TRUE(map.saturated());
  EXPECT_THROW(sfm::VoxelMap(0.0, 2), std::invalid_argument);
}
