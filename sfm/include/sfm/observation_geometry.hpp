#pragma once
#include "sfm/mapping.hpp"
#include "sfm/depth_consistency.hpp"
#include "sfm/observation_journal.hpp"
#ifdef SFM_WITH_TENSORRT
#include "sfm_perception/geometry.hpp"
#endif
#include <memory>

namespace sfm {
struct PreparedGeometry {
  Cloud cloud;
  std::vector<uint64_t> regions;
  std::vector<Eigen::Vector3f> normals;
  FusionView view;
  cv::Mat raw_weight,raw_prediction,raw_regions,overlay;
  std::shared_ptr<void> owner;
};
// One processor per live map/replay. Adopting a corrected map also adopts its
// depth history, so temporal tests continue in the corrected coordinate frame.
class ObservationGeometry {
  FusionConfig config_;
  DepthConsistency cpu_;
#ifdef SFM_WITH_TENSORRT
  std::unique_ptr<sfm_perception::GeometryPipeline> gpu_;
#endif
public:
  explicit ObservationGeometry(FusionConfig config,bool cuda=false):config_(config),cpu_(config) {
#ifdef SFM_WITH_TENSORRT
    if(cuda)gpu_=std::make_unique<sfm_perception::GeometryPipeline>();
#else
    if(cuda)throw std::invalid_argument("CUDA geometry requires SFM_WITH_TENSORRT");
#endif
  }
  DepthGateStats stats()const {
#ifdef SFM_WITH_TENSORRT
    if(gpu_){auto s=gpu_->stats();return {s.boundary,s.temporal,s.anchor};}
#endif
    return cpu_.stats();
  }
  PreparedGeometry prepare(const ObservationRecord&record,const Eigen::Isometry3d&pose,int stride,double minimum,double maximum,bool overlay=false
#ifdef SFM_WITH_TENSORRT
    ,const sfm_perception::DeviceGeometryInput&device={}
#endif
  ) {
    PreparedGeometry out;
    out.view={pose,record.depth,record.weight,record.source,record.regions,record.fx,record.fy,record.cx,record.cy,maximum};
    out.view.stamp=record.stamp*1e-9;
#ifdef SFM_WITH_TENSORRT
    if(gpu_) {
      sfm_perception::GeometryConfig c;
      c.generate_overlay=overlay;
      c.width=record.bgr.cols;c.height=record.bgr.rows;c.stride=stride;
      c.fx=record.fx;c.fy=record.fy;c.cx=record.cx;c.cy=record.cy;c.minimum=minimum;c.maximum=maximum;c.stamp=out.view.stamp;
      c.absolute_tolerance=config_.absolute_tolerance;c.relative_tolerance=config_.relative_tolerance;c.baseline=config_.view_baseline;
      for(int r=0;r<3;++r)for(int col=0;col<4;++col)c.world_from_camera[r*4+col]=pose.matrix()(r,col);
      auto result=gpu_->process(c,record.bgr,record.depth,record.weight,record.source,record.prediction,record.regions,record.labels,device);
      out.view.depth=result.raw_depth;out.view.source=result.raw_source;
      out.raw_weight=result.raw_weight;out.raw_prediction=result.raw_prediction;out.raw_regions=result.raw_regions;out.overlay=result.overlay;
      out.view.weight=result.weight;out.view.regions=result.regions;out.view.independent=result.independent;out.owner=std::move(result.owner);
      out.cloud.reserve(result.count);out.normals.reserve(result.count);out.regions.reserve(result.count);
      for(size_t i=0;i<result.count;++i) {
        const auto&p=result.points[i];Point point;
        point.x=p.x;point.y=p.y;point.z=p.z;point.rgba=p.rgb;point.label=p.label;
        point.depth_confidence=p.weight;point.depth_source=p.source;out.cloud.push_back(point);
        out.normals.emplace_back(p.nx,p.ny,p.nz);
        if(!result.raw_regions.empty())out.regions.push_back(p.region);
      }
      return out;
    }
#endif
    auto filtered=cpu_.filter(out.view,record.prediction);
    out.view.weight=filtered.weight;out.view.regions=filtered.regions;out.view.independent=filtered.independent;
    std::vector<uint16_t> regions;
    out.cloud=project(record.bgr,record.depth,record.labels,record.fx,record.fy,record.cx,record.cy,stride,minimum,maximum,pose,
      filtered.regions,record.regions.empty()?nullptr:&regions,filtered.weight,record.source,filtered.normals,&out.normals);
    out.regions.assign(regions.begin(),regions.end());return out;
  }
};
inline void integrateObservation(VoxelMap&map,const ObservationRecord&record,const PreparedGeometry&geometry) {
  map.integrate(geometry.cloud,geometry.regions,record.embeddings,record.confidence,&geometry.view,geometry.normals);
}
}
