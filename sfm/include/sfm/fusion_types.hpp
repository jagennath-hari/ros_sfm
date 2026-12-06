#pragma once
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <array>
#include <cstdint>
#include <vector>

namespace sfm {
struct FusionConfig {
  int confirmation_views{3}, semantic_views{2}, candidate_ttl{30}, maintenance_interval{10};
  size_t max_candidates{200000}, max_edges{200000};
  double view_baseline{.10}, absolute_tolerance{.08}, relative_tolerance{.03};
  double normal_cosine{.8}, merge_cosine{.92}, contradiction_limit{3.}, minimum_agreement{.6};
};
struct FusionView {
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  cv::Mat depth, weight, source, regions;
  double fx{}, fy{}, cx{}, cy{}, max_depth{30.};
  bool independent{false};
  double stamp{};
};
struct SceneRegion {
  uint32_t id{}, feature_id{}, voxel_count{}, observations{};
  Eigen::Vector3d centroid{Eigen::Vector3d::Zero()}, minimum{Eigen::Vector3d::Zero()}, maximum{Eigen::Vector3d::Zero()};
  float agreement{}, depth_weight{};
};
struct SceneRelation {uint32_t source{}, target{}, observations{};};
struct Scene {std::vector<SceneRegion> regions;std::vector<SceneRelation> relations;};
struct FusionStats {
  uint64_t promoted{}, expired{}, contradicted{}, merged{}, dropped_candidates{}, removed_features{};
};
// A small set of genuinely separated camera positions, rather than a frame
// counter. Revisiting A after B does not count A as another confirming view.
struct ViewSupport {
  std::array<Eigen::Vector3f,8> positions;
  uint8_t size{},next{};
  ViewSupport(){for(auto &position:positions)position.setZero();}
  bool observe(const Eigen::Vector3d &position,double baseline) {
    for(int i=0;i<size;++i)if((positions[i].cast<double>()-position).norm()<baseline)return false;
    if(size<positions.size())positions[size++]=position.cast<float>();
    else {positions[next]=position.cast<float>();next=(next+1)%positions.size();}
    return true;
  }
};
}
