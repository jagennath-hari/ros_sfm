#include <gtest/gtest.h>
#include "sfm_frames/tree.hpp"
#include <limits>
using sfm_frames::StaticEdge;

TEST(Tree, AcceptsSensorChainWithExternalDynamicRoot) {
  std::vector<StaticEdge> edges = {{"body", "lidar", {0.1, 0.2, 0.3}, {0, 0, 0, 1}},
    {"lidar", "camera", {0.2, 0, 0}, {0, 0, 0, 1}},
    {"camera", "optical", {0, 0, 0}, {-0.5, 0.5, -0.5, 0.5}}};
  EXPECT_NO_THROW(sfm_frames::validate(edges));
  EXPECT_NO_THROW(sfm_frames::validate({}));
}
TEST(Tree, RejectsConflictingParentsAndCycles) {
  StaticEdge a{"body", "camera", {0, 0, 0}, {0, 0, 0, 1}};
  auto b = a;
  b.parent = "lidar";
  EXPECT_THROW(sfm_frames::validate({a, b}), std::invalid_argument);
  b.parent = "camera"; b.child = "body";
  EXPECT_THROW(sfm_frames::validate({a, b}), std::invalid_argument);
  b.parent = b.child;
  EXPECT_THROW(sfm_frames::validate({b}), std::invalid_argument);
}
TEST(Tree, RejectsInvalidCalibrationInsteadOfInventingIdentity) {
  StaticEdge a{"body", "camera", {0, 0, 0}, {0, 0, 0, 0}};
  EXPECT_THROW(sfm_frames::validate({a}), std::invalid_argument);
  a.quaternion[3] = 1;
  a.translation[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(sfm_frames::validate({a}), std::invalid_argument);
  a.translation[0] = 0; a.parent = "/body";
  EXPECT_THROW(sfm_frames::validate({a}), std::invalid_argument);
}
