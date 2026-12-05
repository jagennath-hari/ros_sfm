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
    const cv::Mat &depth_weight=cv::Mat(),const cv::Mat &depth_source=cv::Mat()) {
  if (bgr.type() != CV_8UC3 || bgr.size() != depth.size() ||
      labels.type() != CV_8UC1 || labels.size() != bgr.size()) {
    throw std::invalid_argument("RGB, registered depth and labels must have matching dimensions");
  }
  if (!std::isfinite(fx) || !std::isfinite(fy) || fx <= 0 || fy <= 0 ||
      !std::isfinite(cx) || !std::isfinite(cy) || stride < 1) {
    throw std::invalid_argument("Invalid intrinsics or pixel_stride");
  }
  if((!depth_weight.empty() && (depth_weight.type()!=CV_32FC1 || depth_weight.size()!=bgr.size())) ||
     (!depth_source.empty() && (depth_source.type()!=CV_8UC1 || depth_source.size()!=bgr.size())))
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
    }
  }
  return cloud;
}

// Stable voxel indices keep cloud and sidecar order identical without sorting
// the complete map. Integer hashing makes insertion independent of map size.
class VoxelMap {
  struct Key {
    int64_t x,y,z;
    bool operator==(const Key &b) const {return x==b.x && y==b.y && z==b.z;}
  };
  struct Hash {
    size_t operator()(const Key &k)const {
      size_t h=std::hash<int64_t>{}(k.x);
      h^=std::hash<int64_t>{}(k.y)+0x9e3779b9+(h<<6)+(h>>2);
      return h^(std::hash<int64_t>{}(k.z)+0x9e3779b9+(h<<6)+(h>>2));
    }
  };
  struct Observation { Point point;uint32_t alternate{};float weight{},other_weight{},total{},geometry_weight{};uint64_t legacy_region{}; };
  struct Feature {std::array<float,512> mean{};float weight{},norm{},query{};uint32_t observations{};};
  struct Reduced {Point point{};double x{},y{},z{},r{},g{},b{},weight{};uint32_t source{};size_t count{};std::map<uint64_t,size_t> regions;};
public:
  VoxelMap(double leaf,size_t capacity,size_t feature_capacity=100000,float cosine=.8f,float overlap=.25f)
      :leaf_(leaf),capacity_(capacity),feature_capacity_(feature_capacity),cosine_(cosine),overlap_(overlap) {
    if(!std::isfinite(leaf) || leaf<=0 || !capacity || !feature_capacity ||
       !std::isfinite(cosine) || cosine<0 || cosine>1 || !std::isfinite(overlap) || overlap<=0 || overlap>1)
      throw std::invalid_argument("Invalid voxel/feature capacity or association settings");
  }
  void insert(const Cloud &cloud,const std::vector<uint64_t> &regions={}) {
    integrate(cloud,regions,{},{});
  }
  void integrate(const Cloud &cloud,const std::vector<uint64_t> &regions,
                 const std::vector<float> &embeddings,const std::vector<float> &confidence) {
    if((!regions.empty() && regions.size()!=cloud.size()) || embeddings.size()!=confidence.size()*512)
      throw std::invalid_argument("Point/region/feature dimensions do not match");
    std::unordered_map<Key,Reduced,Hash> reduced;
    std::vector<Key> order;order.reserve(cloud.size());
    for(size_t i=0;i<cloud.size();++i) {
      const auto &p=cloud[i];if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))continue;
      Key key=keyFor(p);auto [it,added]=reduced.try_emplace(key);if(added)order.push_back(key);
      auto &v=it->second;float w=std::clamp(p.depth_confidence,0.f,1.f);
      if(!std::isfinite(w) || w<=0)continue;
      v.point=p;v.x+=p.x*w;v.y+=p.y*w;v.z+=p.z*w;v.r+=p.r*w;v.g+=p.g*w;v.b+=p.b*w;
      v.weight+=w;v.source|=p.depth_source;++v.count;
      if(!regions.empty() && regions[i]) ++v.regions[regions[i]];
    }
    // One bounded vote per voxel per frame; image sampling density cannot
    // create extra temporal support. Association uses existing 3D overlap.
    std::vector<std::map<uint32_t,size_t>> overlaps(confidence.size());
    std::vector<size_t> supports(confidence.size());
    std::vector<double> region_weights(confidence.size());
    for(const auto &key:order) {
      auto &v=reduced.at(key);if(!v.count)continue;v.point.x=v.x/v.weight;v.point.y=v.y/v.weight;v.point.z=v.z/v.weight;
      v.point.r=v.r/v.weight;v.point.g=v.g/v.weight;v.point.b=v.b/v.weight;v.point.depth_confidence=v.weight/v.count;v.point.depth_source=v.source;
      uint64_t region=dominant(v);
      if(region && region<=confidence.size()) {
        ++supports[region-1];region_weights[region-1]+=v.point.depth_confidence;auto found=lookup_.find(key);
        if(found!=lookup_.end()) {
          const auto &state=points_[found->second];const auto &old=state.point;
          if(close(old,v.point)) {
            if(old.feature_id)++overlaps[region-1][old.feature_id];
            if(state.alternate)++overlaps[region-1][state.alternate];
          }
        }
      }
    }
    std::vector<uint32_t> associations(confidence.size());
    for(size_t r=0;r<confidence.size();++r) {
      if(!supports[r] || !std::isfinite(confidence[r]) || confidence[r]<=0)continue;
      const float *input=embeddings.data()+r*512;float norm=0;
      for(int d=0;d<512;++d) {if(!std::isfinite(input[d]))throw std::invalid_argument("Non-finite embedding");norm+=input[d]*input[d];}
      if(norm<1e-8f)continue;norm=std::sqrt(norm);
      uint32_t id=0;size_t best=0;
      for(const auto &[candidate,count]:overlaps[r]) {
        const auto &feature=features_.at(candidate-1);float dot=0;
        for(int d=0;d<512;++d)dot+=feature.mean[d]*input[d];
        if(count>=3 && count>=supports[r]*overlap_ && feature.norm>0 &&
           dot/(norm*feature.norm)>=cosine_ && (count>best || (count==best && candidate<id))) {best=count;id=candidate;}
      }
      if(!id) {
        if(features_.size()>=feature_capacity_) {feature_saturated_=true;continue;}
        features_.emplace_back();id=features_.size();
      }
      associations[r]=id;auto &feature=features_[id-1];
      float w=std::min(confidence[r],1.f)*region_weights[r]/supports[r],previous=std::min(feature.weight,32.f-w);
      for(int d=0;d<512;++d)feature.mean[d]=(feature.mean[d]*previous+(input[d]/norm)*w)/(previous+w);
      feature.weight=previous+w;feature.norm=0;
      for(float value:feature.mean)feature.norm+=value*value;feature.norm=std::sqrt(feature.norm);
      if(feature.observations<std::numeric_limits<uint32_t>::max())++feature.observations;
      updateQuery(feature);
    }
    for(const auto &key:order) {
      const auto &v=reduced.at(key);if(!v.count)continue;auto found=lookup_.find(key);
      if(found==lookup_.end()) {
        if(points_.size()>=capacity_) {saturated_=true;continue;}
        size_t index=points_.size();lookup_.emplace(key,index);points_.push_back({});found=lookup_.find(key);
        points_.back().point=v.point;points_.back().point.observation_count=0;
      }
      auto &state=points_[found->second];auto &p=state.point;
      float incoming=v.point.depth_confidence;
      float weight=std::min(state.geometry_weight,32.f-incoming);
      p.x=(p.x*weight+v.point.x*incoming)/(weight+incoming);p.y=(p.y*weight+v.point.y*incoming)/(weight+incoming);p.z=(p.z*weight+v.point.z*incoming)/(weight+incoming);
      p.r=(p.r*weight+v.point.r*incoming)/(weight+incoming);p.g=(p.g*weight+v.point.g*incoming)/(weight+incoming);p.b=(p.b*weight+v.point.b*incoming)/(weight+incoming);
      p.depth_confidence=(p.depth_confidence*weight+incoming*incoming)/(weight+incoming);
      p.depth_source|=v.point.depth_source;state.geometry_weight=weight+incoming;
      if(p.observation_count<std::numeric_limits<uint32_t>::max())++p.observation_count;
      p.label=v.point.label;state.legacy_region=dominant(v);
      uint64_t local=dominant(v);
      if(local && local<=associations.size() && associations[local-1]) {
        uint32_t id=associations[local-1];float w=std::min(confidence[local-1],1.f)*v.point.depth_confidence;
        if(state.total+w>32) {float scale=(32-w)/state.total;state.weight*=scale;state.other_weight*=scale;state.total*=scale;}
        state.total+=w;
        if(!p.feature_id || p.feature_id==id) {p.feature_id=id;state.weight+=w;}
        else if(state.alternate==id)state.other_weight+=w;
        else if(w>state.other_weight) {state.alternate=id;state.other_weight=w;}
        if(state.other_weight>state.weight*1.2f && state.other_weight>=1.5f) {
          std::swap(p.feature_id,state.alternate);std::swap(state.weight,state.other_weight);
        }
        p.semantic_confidence=state.weight/std::max(state.total,1e-6f);
      }
    }
  }
  Cloud cloud() const {
    Cloud result;result.reserve(points_.size());
    for(const auto &state:points_) {auto p=state.point;p.query_score=p.feature_id?features_.at(p.feature_id-1).query:0;result.push_back(p);}
    return result;
  }
  std::vector<uint64_t> regionIndices()const {
    std::vector<uint64_t> result;result.reserve(points_.size());
    for(const auto &v:points_)result.push_back(v.point.feature_id?v.point.feature_id:v.legacy_region);return result;
  }
  std::vector<float> featureTable()const {
    std::vector<float> result;result.reserve(features_.size()*512);
    for(const auto &f:features_)for(float v:f.mean)result.push_back(f.norm>0?v/f.norm:0);return result;
  }
  size_t featureCount()const{return features_.size();}
  bool featureSaturated()const{return feature_saturated_;}
  bool saturated()const{return saturated_;}
  void setQuery(const std::vector<double> &embedding) {
    if(!embedding.empty() && embedding.size()!=512)throw std::invalid_argument("query_embedding needs 512 values or an empty array");
    double norm=0;for(double x:embedding){if(!std::isfinite(x))throw std::invalid_argument("Non-finite query");norm+=x*x;}
    if(!embedding.empty() && norm<1e-12)throw std::invalid_argument("Query embedding is zero");
    query_.fill(0);for(size_t i=0;i<embedding.size();++i)query_[i]=embedding[i]/std::sqrt(norm);
    for(auto &f:features_)updateQuery(f);
  }
private:
  Key keyFor(const Point &p)const {
    double x=std::floor(double(p.x)/leaf_),y=std::floor(double(p.y)/leaf_),z=std::floor(double(p.z)/leaf_);
    constexpr double limit=double(std::numeric_limits<int64_t>::max())/2;
    if(std::abs(x)>limit||std::abs(y)>limit||std::abs(z)>limit)throw std::invalid_argument("Point outside voxel index range");
    return {int64_t(x),int64_t(y),int64_t(z)};
  }
  bool close(const Point&a,const Point&b)const {return std::pow(a.x-b.x,2)+std::pow(a.y-b.y,2)+std::pow(a.z-b.z,2)<=leaf_*leaf_;}
  static uint64_t dominant(const Reduced &v) {uint64_t id=0;size_t count=0;for(auto [r,n]:v.regions)if(n>count){count=n;id=r;}return id;}
  void updateQuery(Feature &f) {f.query=0;if(f.norm>0)for(int d=0;d<512;++d)f.query+=f.mean[d]*query_[d]/f.norm;}
  double leaf_;size_t capacity_,feature_capacity_;float cosine_,overlap_;
  bool saturated_{false},feature_saturated_{false};std::array<float,512> query_{};
  std::unordered_map<Key,size_t,Hash> lookup_;std::vector<Observation> points_;std::vector<Feature> features_;
};
} // namespace sfm
