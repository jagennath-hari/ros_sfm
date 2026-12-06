#pragma once
#include <pcl/point_types.h>
#include <pcl/register_point_struct.h>
#include <cstdint>

namespace sfm {
struct EIGEN_ALIGN16 Point {
  PCL_ADD_POINT4D;
  PCL_ADD_RGB;
  std::uint32_t label{0}; // Optional legacy classifier output; automatic mapping leaves this unknown.
  std::uint32_t feature_id{0}; // One-based row in region_features.f32; zero is unknown.
  std::uint32_t region_id{0}; // Persistent scene-graph identity; independent of feature-table compaction.
  std::uint32_t object_id{0}; // Reconciled object grouping; surface regions remain distinct.
  std::uint32_t observation_count{0}; // Distinct integrated frames, not image pixels.
  float semantic_confidence{0}; // Weighted temporal agreement, not a calibrated probability.
  float depth_confidence{1};
  std::uint32_t depth_source{1}; // bitmask: 1 measured, 2 predicted, 3 mixed.
  float query_score{0}; // Cosine to the optional query embedding.
  Point() {x=y=z=0;data[3]=1;rgba=0;}
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}
POINT_CLOUD_REGISTER_POINT_STRUCT(sfm::Point,
  (float,x,x)(float,y,y)(float,z,z)(float,rgb,rgb)
  (std::uint32_t,label,label)(std::uint32_t,feature_id,feature_id)(std::uint32_t,region_id,region_id)
  (std::uint32_t,object_id,object_id)
  (std::uint32_t,observation_count,observation_count)
  (float,semantic_confidence,semantic_confidence)(float,query_score,query_score)
  (float,depth_confidence,depth_confidence)(std::uint32_t,depth_source,depth_source))
