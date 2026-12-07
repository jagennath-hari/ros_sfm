#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <vector>

namespace sfm {
struct TimedPose {int64_t stamp{};Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};};
inline Eigen::Isometry3d interpolatePose(const Eigen::Isometry3d&a,const Eigen::Isometry3d&b,double alpha) {
  Eigen::Isometry3d out=Eigen::Isometry3d::Identity();
  out.translation()=(1-alpha)*a.translation()+alpha*b.translation();
  out.linear()=Eigen::Quaterniond(a.linear()).slerp(alpha,Eigen::Quaterniond(b.linear())).normalized().toRotationMatrix();
  return out;
}
struct PoseField {
  uint64_t revision{};std::vector<TimedPose> anchors;
  Eigen::Isometry3d correction(int64_t stamp)const {
    if(anchors.empty())return Eigen::Isometry3d::Identity();
    auto hi=std::lower_bound(anchors.begin(),anchors.end(),stamp,[](const auto&a,int64_t t){return a.stamp<t;});
    if(hi==anchors.begin())return hi->pose;
    if(hi==anchors.end())return anchors.back().pose;
    const auto&lo=*std::prev(hi);return interpolatePose(lo.pose,hi->pose,double(stamp-lo.stamp)/double(hi->stamp-lo.stamp));
  }
  Eigen::Isometry3d apply(int64_t stamp,const Eigen::Isometry3d&original)const{return correction(stamp)*original;}
};

// Optimized poses and their original odometry poses must name the same body.
// Original anchor poses remain available after the bounded high-rate buffer rolls.
class PoseCorrectionTracker {
  size_t capacity_;double max_gap_;std::map<int64_t,Eigen::Isometry3d> raw_,original_anchors_;PoseField field_;
public:
  PoseCorrectionTracker(size_t capacity=200000,double max_gap=.25):capacity_(capacity),max_gap_(max_gap) {
    if(capacity<2 || !std::isfinite(max_gap) || max_gap<=0)throw std::invalid_argument("Invalid correction odometry buffer");
  }
  void observe(const TimedPose&sample) {
    if(!sample.pose.matrix().allFinite())throw std::invalid_argument("Non-finite source odometry");
    raw_[sample.stamp]=sample.pose;while(raw_.size()>capacity_)raw_.erase(raw_.begin());
  }
  const PoseField&field()const{return field_;}
  bool update(const std::vector<TimedPose>&optimized) {
    if(optimized.empty())throw std::invalid_argument("Optimized path is empty");
    if(!field_.anchors.empty() && optimized.back().stamp<field_.anchors.back().stamp)return false;
    std::vector<TimedPose> corrections;std::map<int64_t,Eigen::Isometry3d> originals;
    for(size_t i=0;i<optimized.size();++i) {
      const auto&p=optimized[i];
      if(!p.pose.matrix().allFinite() || (i && p.stamp<=optimized[i-1].stamp))throw std::invalid_argument("Optimized path timestamps must increase and poses must be finite");
      Eigen::Isometry3d original;
      auto remembered=original_anchors_.find(p.stamp);
      if(remembered!=original_anchors_.end())original=remembered->second;
      else {
        auto hi=raw_.lower_bound(p.stamp);
        if(hi!=raw_.end() && hi->first==p.stamp)original=hi->second;
        else {
          if(hi==raw_.begin() || hi==raw_.end())throw std::runtime_error("Optimized anchor has no matching original odometry; increase pose_history_samples if history was evicted");
          auto lo=std::prev(hi);if((hi->first-lo->first)*1e-9>max_gap_)throw std::runtime_error("Original odometry gap exceeds pose_history_max_gap");
          original=interpolatePose(lo->second,hi->second,double(p.stamp-lo->first)/double(hi->first-lo->first));
        }
      }
      originals.emplace(p.stamp,original);corrections.push_back({p.stamp,p.pose*original.inverse()});
    }
    bool changed=corrections.size()!=field_.anchors.size();
    if(!changed)for(size_t i=0;i<corrections.size();++i)if(corrections[i].stamp!=field_.anchors[i].stamp ||
        (corrections[i].pose.matrix()-field_.anchors[i].pose.matrix()).cwiseAbs().maxCoeff()>1e-9){changed=true;break;}
    if(changed){original_anchors_.insert(originals.begin(),originals.end());field_.anchors=std::move(corrections);++field_.revision;}
    return changed;
  }
};
}
