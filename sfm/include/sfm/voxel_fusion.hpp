#pragma once
#include "sfm/fusion_types.hpp"
#include "sfm/object_graph.hpp"
#include "sfm/point.hpp"
#include <pcl/point_cloud.h>
#include <unordered_set>
#include <unordered_map>
#include <array>
#include <map>
#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <set>
#include <type_traits>

namespace sfm {
using Cloud=pcl::PointCloud<Point>;
class VoxelMap {
  struct Key {
    int64_t x,y,z;
    bool operator==(const Key &b)const{return x==b.x && y==b.y && z==b.z;}
  };
  struct Hash {
    size_t operator()(const Key &k)const {
      size_t h=std::hash<int64_t>{}(k.x);
      h^=std::hash<int64_t>{}(k.y)+0x9e3779b9+(h<<6)+(h>>2);
      return h^(std::hash<int64_t>{}(k.z)+0x9e3779b9+(h<<6)+(h>>2));
    }
  };
  struct Observation {
    Point point;Key key{};Eigen::Vector3f normal{Eigen::Vector3f::Zero()};
    uint32_t alternate{};float weight{},other_weight{},total{},geometry_weight{},contradictions{};
    uint64_t legacy_region{},visible_frame{},semantic_frame{};bool active{true};
  };
  struct Feature {
    std::vector<float> mean;
    explicit Feature(size_t dimension):mean(dimension,0){}
    float weight{},norm{},query{};
    uint32_t observations{},uid{},parent{};uint64_t last_frame{};ViewSupport views;bool qualified{};
  };
  struct Reduced {
    Point point{};Eigen::Vector3f normal{Eigen::Vector3f::Zero()};
    double x{},y{},z{},r{},g{},b{},weight{};uint32_t source{},initial_support{1};size_t count{};
    double mx{},my{},mz{},mr{},mg{},mb{},measured_weight{};size_t measured_count{};
    Eigen::Vector3f measured_normal{Eigen::Vector3f::Zero()};
    std::map<uint64_t,size_t> regions,measured_regions;
  };
  struct Candidate {Point point;Eigen::Vector3f normal{Eigen::Vector3f::Zero()};ViewSupport views;float weight{};uint64_t created{},seen{};};
  struct Edge {uint32_t observations{},normal_observations{};uint64_t frame{},normal_frame{},novel_frame{};ViewSupport views;};
  using Pair=std::pair<uint32_t,uint32_t>;
  struct PairHash {size_t operator()(const Pair&p)const{return (uint64_t(p.first)<<32)|p.second;}};
public:
  VoxelMap(double leaf,size_t capacity,size_t feature_capacity=100000,float cosine=.8f,float overlap=.25f,
           FusionConfig config={},size_t dimension=512)
      :leaf_(leaf),capacity_(capacity),feature_capacity_(feature_capacity),cosine_(cosine),overlap_(overlap),config_(config),dimension_(dimension),query_(dimension,0) {
    if(dimension<1 || dimension>4096 || !std::isfinite(leaf) || leaf<=0 || !capacity || !feature_capacity ||
       !std::isfinite(cosine) || cosine<0 || cosine>1 || !std::isfinite(overlap) || overlap<=0 || overlap>1 ||
       config.confirmation_views<2 || config.confirmation_views>8 || config.semantic_views<1 || config.semantic_views>8 ||
       config.candidate_ttl<1 || config.maintenance_interval<1 || !config.max_candidates || !config.max_edges ||
       !std::isfinite(config.view_baseline) || config.view_baseline<=0 ||
       !std::isfinite(config.absolute_tolerance) || config.absolute_tolerance<=0 ||
       !std::isfinite(config.relative_tolerance) || config.relative_tolerance<0 ||
       !std::isfinite(config.normal_cosine) || config.normal_cosine<0 || config.normal_cosine>1 ||
       !std::isfinite(config.minimum_agreement) || config.minimum_agreement<0 || config.minimum_agreement>1 ||
       config.object_confirmation_views<2 || config.object_confirmation_views>8 || !std::isfinite(config.object_cosine) || config.object_cosine<0 || config.object_cosine>1 ||
       !std::isfinite(config.object_max_extent) || config.object_max_extent<=0 || !std::isfinite(config.contradiction_limit) || config.contradiction_limit<=0)
      throw std::invalid_argument("Invalid voxel, region or multi-view fusion settings");
  }
  void insert(const Cloud &cloud,const std::vector<uint64_t>&regions={}){integrate(cloud,regions,{},{});}
  void integrate(const Cloud &cloud,const std::vector<uint64_t> &regions,
      const std::vector<float> &embeddings,const std::vector<float> &confidence,
      const FusionView *view=nullptr,const std::vector<Eigen::Vector3f> &normals={}) {
    if((!regions.empty() && regions.size()!=cloud.size()) || embeddings.size()!=confidence.size()*dimension_ ||
       (!normals.empty() && normals.size()!=cloud.size()))throw std::invalid_argument("Point/region/feature dimensions do not match");
    if(view && (!view->pose.matrix().allFinite() || !std::isfinite(view->max_depth) || view->max_depth<=0 ||
       (!view->depth.empty() && (view->depth.type()!=CV_32FC1 || view->weight.type()!=CV_32FC1 || view->source.type()!=CV_8UC1 ||
        view->depth.size()!=view->weight.size() || view->depth.size()!=view->source.size() ||
        !std::isfinite(view->fx) || !std::isfinite(view->fy) || view->fx<=0 || view->fy<=0 ||
        !std::isfinite(view->cx) || !std::isfinite(view->cy) ||
        (!view->regions.empty() && (view->regions.type()!=CV_16UC1 || view->regions.size()!=view->depth.size()))))))
      throw std::invalid_argument("Fusion view requires finite camera geometry and matching metric images");
    ++frame_;
    last_associations_.assign(confidence.size(),0);
    std::vector<std::map<uint32_t,size_t>> image_overlap(confidence.size());
    std::unordered_map<uint32_t,size_t> visible_support;
    if(view && (view->independent || frame_%config_.maintenance_interval==0))observeVisibility(*view,image_overlap,visible_support);
    std::unordered_map<Key,Reduced,Hash> reduced;std::vector<Key> order;order.reserve(cloud.size());
    for(size_t i=0;i<cloud.size();++i) {
      const auto&p=cloud[i];float w=std::clamp(p.depth_confidence,0.f,1.f);
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||!std::isfinite(w)||w<=0)continue;
      auto key=keyFor(p);auto [it,added]=reduced.try_emplace(key);if(added)order.push_back(key);
      auto &v=it->second;v.point=p;double weight=w;
      v.x+=p.x*weight;v.y+=p.y*weight;v.z+=p.z*weight;v.r+=p.r*weight;v.g+=p.g*weight;v.b+=p.b*weight;
      v.weight+=w;v.source|=p.depth_source;++v.count;
      if(!normals.empty() && normals[i].allFinite())v.normal+=normals[i]*w;
      if(!regions.empty() && regions[i])++v.regions[regions[i]];
      if(p.depth_source&1) {
        v.mx+=p.x*weight;v.my+=p.y*weight;v.mz+=p.z*weight;v.mr+=p.r*weight;v.mg+=p.g*weight;v.mb+=p.b*weight;
        v.measured_weight+=weight;++v.measured_count;
        if(!normals.empty() && normals[i].allFinite())v.measured_normal+=normals[i]*w;
        if(!regions.empty() && regions[i])++v.measured_regions[regions[i]];
      }
    }
    std::vector<std::pair<size_t,Key>> accepted;accepted.reserve(order.size());
    // Allocate only measured surfaces or predictions confirmed from distinct
    // camera positions. Unconfirmed regions cannot allocate feature entries.
    for(const auto &key:order) {
      auto &v=reduced.at(key);
      // Dense predicted pixels cannot outvote a measured anchor by count.
      if(v.measured_count) {
        v.x=v.mx;v.y=v.my;v.z=v.mz;v.r=v.mr;v.g=v.mg;v.b=v.mb;v.weight=v.measured_weight;v.count=v.measured_count;
        v.source=1;v.normal=v.measured_normal;v.regions=std::move(v.measured_regions);
      }
      v.point.x=v.x/v.weight;v.point.y=v.y/v.weight;v.point.z=v.z/v.weight;
      v.point.r=std::lround(v.r/v.weight);v.point.g=std::lround(v.g/v.weight);v.point.b=std::lround(v.b/v.weight);
      v.point.depth_confidence=v.weight/v.count;v.point.depth_source=v.source;
      if(v.normal.norm()>1e-6)v.normal.normalize();
      size_t index=findSurface(key,v.point,v.normal,view!=nullptr);
      if(index==missing) {
        if(lookup_.count(key))continue;
        if(view && !(v.source&1) && !confirmPrediction(key,v,*view))continue;
        auto storage_key=keyFor(v.point);index=findSurface(storage_key,v.point,v.normal,view!=nullptr);
        if(index==missing) {
          if(lookup_.count(storage_key))continue;
          if(active_>=capacity_) {saturated_=true;continue;}
          Observation state;state.point=v.point;state.point.feature_id=0;state.point.region_id=0;
          state.point.observation_count=v.initial_support-1;state.key=storage_key;state.normal=v.normal;
          state.geometry_weight=(v.initial_support-1)*v.point.depth_confidence;
          if(free_.empty()){index=points_.size();points_.push_back(state);}else{index=free_.back();free_.pop_back();points_[index]=state;}
          lookup_[storage_key]=index;blocks_[blockFor(v.point)].push_back(index);++active_;
        }
      }
      accepted.emplace_back(index,key);
    }
    std::vector<std::map<uint32_t,size_t>> overlaps(confidence.size());
    std::vector<std::unordered_set<size_t>> supported_surfaces(confidence.size());
    std::vector<size_t> supports(confidence.size());std::vector<double> reliability(confidence.size());
    for(const auto &[index,key]:accepted) {
      const auto &v=reduced.at(key);auto r=dominant(v);if(!r || r>confidence.size())continue;
      if(!supported_surfaces[r-1].insert(index).second)continue;
      ++supports[r-1];reliability[r-1]+=v.point.depth_confidence;
      // Geometry association is local in space, including adjacent voxel cells.
      std::set<uint32_t> matches;
      neighbours(key,[&](const Key&candidate){auto it=lookup_.find(candidate);if(it==lookup_.end())return;
        const auto&s=points_[it->second];if(!compatible(v.point,v.normal,s.point,s.normal,leaf_*1.5))return;
        if(auto id=root(s.point.feature_id))matches.insert(id);
        if(auto id=root(s.alternate))matches.insert(id);
      });
      for(auto id:matches)++overlaps[r-1][id];
    }
    std::map<uint32_t,std::map<size_t,size_t>> object_mask_scores;
    std::map<uint32_t,uint32_t> feature_rows_by_uid;
    std::vector<uint32_t> associations(confidence.size());
    std::vector<std::set<uint32_t>> surface_candidates(confidence.size());
    for(size_t r=0;r<confidence.size();++r) {
      if(supports[r]<3 || !std::isfinite(confidence[r]) || confidence[r]<=0)continue;
      const float *input=embeddings.data()+r*dimension_;float norm=0;
      for(int d=0;d<dimension_;++d){if(!std::isfinite(input[d]))throw std::invalid_argument("Non-finite embedding");norm+=input[d]*input[d];}
      if(norm<1e-8)continue;norm=std::sqrt(norm);
      uint32_t id=0;float best=-1;std::vector<uint32_t> compatible_regions;
      for(const auto &[candidate,count]:overlaps[r]) {
        const auto&feature=features_.at(candidate-1);float similarity=dot(feature,input)/norm;
        if(count<3 || count<supports[r]*overlap_ || similarity<cosine_)continue;
        auto projected=image_overlap[r].find(candidate);auto visible=visible_support.find(candidate);
        if(visible!=visible_support.end() && visible->second>=3 &&
           (projected==image_overlap[r].end() || projected->second<3))continue;
        float image_agreement=visible==visible_support.end()?0.f:float(projected->second)/visible->second;
        float score=.6f*float(count)/supports[r]+.25f*similarity+.15f*image_agreement;
        compatible_regions.push_back(candidate);
        if(score>best || (score==best && candidate<id)){id=candidate;best=score;}
      }
      if(!id) {
        if(features_.size()>=feature_capacity_) {feature_saturated_=true;continue;}
        if(next_uid_==std::numeric_limits<uint32_t>::max())throw std::runtime_error("Persistent region ID range exhausted");
        features_.emplace_back(dimension_);id=features_.size();features_.back().uid=++next_uid_;features_.back().parent=id;objects_.ensure(features_.back().uid);
      }
      associations[r]=id;surface_candidates[r].insert(id);
      surface_candidates[r].insert(compatible_regions.begin(),compatible_regions.end());
      // One instance mask may cover several geometrically distinct surfaces.
      // Update their semantics without making every voxel adopt one surface ID.
      for(auto target:surface_candidates[r]) {
        auto uid=features_[target-1].uid;feature_rows_by_uid[uid]=target;
        auto matched=overlaps[r].find(target);object_mask_scores[uid][r]+=matched==overlaps[r].end()?supports[r]:matched->second;
      }

    }
    std::map<uint32_t,std::set<size_t>> object_masks;
    for(const auto&[uid,scores]:object_mask_scores) {
      size_t best=0,runner=0,r=0;
      for(const auto&[candidate,count]:scores)if(count>best){runner=best;best=count;r=candidate;}else runner=std::max(runner,count);
      if(best<3 || best<runner*1.5) {
        for(const auto&[candidate,count]:scores)object_masks[uid].insert(candidate);
        continue; // Conflicting masks do not overwrite a persistent prototype.
      }
      object_masks[uid].insert(r);auto&feature=features_[feature_rows_by_uid.at(uid)-1];
      bool novel=!view || feature.views.observe(view->pose.translation(),config_.view_baseline);
      if(novel && feature.last_frame!=frame_) {
        const float*input=embeddings.data()+r*dimension_;float norm=0;for(size_t d=0;d<dimension_;++d)norm+=input[d]*input[d];norm=std::sqrt(norm);
        float w=std::min(confidence[r],1.f)*reliability[r]/supports[r],previous=std::min(feature.weight,32.f-w);
        for(size_t d=0;d<dimension_;++d)feature.mean[d]=(feature.mean[d]*previous+(input[d]/norm)*w)/(previous+w);
        feature.weight=previous+w;feature.norm=0;for(float value:feature.mean)feature.norm+=value*value;feature.norm=std::sqrt(feature.norm);
        increment(feature.observations);feature.last_frame=frame_;
        feature.qualified=!view || feature.views.size>=config_.semantic_views;updateQuery(feature);
        if(feature.qualified)objects_.ensure(feature.uid);
      }
    }
    std::unordered_set<size_t> touched;
    for(const auto &[index,key]:accepted) {
      const auto &v=reduced.at(key);auto &state=points_[index];
      if(touched.insert(index).second)fuseGeometry(index,v);
      auto local=dominant(v);state.legacy_region=local;
      if(local && local<=associations.size() && associations[local-1]) {
        auto target=associations[local-1],current=root(state.point.feature_id);
        if(current && surface_candidates[local-1].count(current))target=current;
        if(features_[target-1].last_frame!=frame_)continue;
        // Each persistent surface receives at most one semantic vote per frame.
        if(state.semantic_frame==frame_)continue;state.semantic_frame=frame_;
        vote(state,target,std::min(confidence[local-1],1.f)*v.point.depth_confidence);
      }
    }
    if(!view || view->independent)updateEdges(touched,view);
    if(view && view->independent) {
      std::set<std::pair<uint32_t,uint32_t>> adjacent;std::map<uint32_t,uint32_t> by_uid;
      for(uint32_t i=0;i<features_.size();++i)if(root(i+1)==i+1)by_uid[features_[i].uid]=i+1;
      for(const auto&[pair,e]:edges_)if(e.observations>=2)adjacent.insert(pair);
      objects_.observe(object_masks,adjacent,view->pose.translation(),config_,[&](auto a,auto b){
        return by_uid.count(a) && by_uid.count(b)?featureSimilarity(by_uid.at(a),by_uid.at(b)):0.f;
      });
    }
    for(size_t i=0;i<associations.size();++i)if(auto id=root(associations[i]))last_associations_[i]=features_[id-1].uid;
    if(frame_%config_.maintenance_interval==0)maintain();
  }
  void maintain() {
    std::vector<bool> used(features_.size());std::vector<size_t> references(features_.size());
    for(const auto&s:points_)if(s.active) {
      auto a=root(s.point.feature_id),b=root(s.alternate);if(a)++references[a-1];if(b && b!=a)++references[b-1];
    }
    for(auto&s:points_)if(s.active) {
      s.point.feature_id=root(s.point.feature_id);s.alternate=root(s.alternate);
      if(s.point.feature_id && references[s.point.feature_id-1]<3){s.point.feature_id=0;s.weight=0;}
      if(s.alternate && references[s.alternate-1]<3){s.alternate=0;s.other_weight=0;}
      if(!s.point.feature_id && s.alternate){s.point.feature_id=s.alternate;s.weight=s.other_weight;s.alternate=0;s.other_weight=0;}
      if(s.alternate && s.alternate==s.point.feature_id){s.weight+=s.other_weight;s.alternate=0;s.other_weight=0;}
      s.point.semantic_confidence=s.weight/std::max(s.total,1e-6f);
      if(s.point.feature_id)used[s.point.feature_id-1]=true;if(s.alternate)used[s.alternate-1]=true;
    }
    std::unordered_map<uint32_t,uint32_t> canonical_uid;
    for(uint32_t i=0;i<features_.size();++i)canonical_uid[features_[i].uid]=features_[root(i+1)-1].uid;
    std::vector<uint32_t> mapping(features_.size());std::vector<Feature> compact;
    for(size_t i=0;i<features_.size();++i)if(used[i]){mapping[i]=compact.size()+1;compact.push_back(features_[i]);compact.back().parent=compact.size();}
    stats_.removed_features+=features_.size()-compact.size();
    auto remap=[&](uint32_t id){return id?mapping[id-1]:0;};
    for(auto&s:points_)if(s.active){s.point.feature_id=remap(s.point.feature_id);s.alternate=remap(s.alternate);}
    features_=std::move(compact);objects_.relabelRegions(canonical_uid);
    std::unordered_set<uint32_t> alive;for(const auto&f:features_)alive.insert(f.uid);
    auto clean_edges=[&](auto &edges) {
      std::decay_t<decltype(edges)> clean;
      for(const auto &[pair,e]:edges) {
        auto a=canonical_uid.find(pair.first),b=canonical_uid.find(pair.second);
        if(a==canonical_uid.end() || b==canonical_uid.end() || a->second==b->second || !alive.count(a->second) || !alive.count(b->second))continue;
        auto key=ordered(a->second,b->second);auto &entry=clean[key];if(entry.observations<e.observations)entry=e;
      }
      edges=std::move(clean);
    };
    clean_edges(edges_);
    for(auto it=candidates_.begin();it!=candidates_.end();) {
      if(frame_-it->second.seen>uint64_t(config_.candidate_ttl) || frame_-it->second.created>uint64_t(config_.candidate_ttl)*3)
        {it=candidates_.erase(it);++stats_.expired;}else ++it;
    }
    std::vector<Observation> points;points.reserve(active_);
    for(auto&s:points_)if(s.active)points.push_back(std::move(s));points_=std::move(points);
    free_.clear();lookup_.clear();blocks_.clear();
    for(size_t i=0;i<points_.size();++i){lookup_[points_[i].key]=i;blocks_[blockFor(points_[i].point)].push_back(i);}
    objects_.reconcile(objectSurfaces(surfaceScene()),config_,leaf_*1.75);
  }
  Cloud cloud(const Scene*snapshot=nullptr)const {
    Scene owned;if(!snapshot && !features_.empty()){owned=scene();snapshot=&owned;}
    std::map<uint32_t,float> scores;if(snapshot)for(const auto&o:snapshot->objects)scores[o.id]=o.query_score;
    Cloud out;out.reserve(active_);
    for(const auto&s:points_)if(s.active) {
      auto p=s.point;uint32_t id=root(p.feature_id);
      if(id && features_[id-1].qualified && p.semantic_confidence>=config_.minimum_agreement){p.feature_id=id;p.region_id=features_[id-1].uid;p.object_id=objects_.object(p.region_id);p.query_score=p.object_id && scores.count(p.object_id)?scores.at(p.object_id):features_[id-1].query;}
      else {p.feature_id=0;p.region_id=0;p.object_id=0;p.query_score=0;p.semantic_confidence=0;}
      out.push_back(p);
    }
    return out;
  }
  Scene surfaceScene()const {
    std::map<uint32_t,SceneRegion> regions;
    for(const auto&s:points_)if(s.active) {
      auto id=root(s.point.feature_id);if(!id || !features_[id-1].qualified || s.point.semantic_confidence<config_.minimum_agreement)continue;
      const auto&f=features_[id-1];auto &n=regions[f.uid];Eigen::Vector3d p(s.point.x,s.point.y,s.point.z);
      if(!n.voxel_count){n.id=f.uid;n.feature_id=id;n.minimum=n.maximum=p;n.observations=f.observations;}
      n.minimum=n.minimum.cwiseMin(p);n.maximum=n.maximum.cwiseMax(p);n.centroid+=p;++n.voxel_count;
      n.agreement+=s.point.semantic_confidence;n.depth_weight+=s.point.depth_confidence;
    }
    Scene out;std::unordered_set<uint32_t> present;
    for(auto &[id,n]:regions)if(n.voxel_count){n.centroid/=n.voxel_count;n.agreement/=n.voxel_count;n.depth_weight/=n.voxel_count;out.regions.push_back(n);present.insert(id);}
    for(const auto &[pair,e]:edges_)if(e.observations>=2 && present.count(pair.first) && present.count(pair.second))out.relations.push_back({pair.first,pair.second,e.observations});
    std::sort(out.relations.begin(),out.relations.end(),[](const auto&a,const auto&b){return std::tie(a.source,a.target)<std::tie(b.source,b.target);});
    return out;
  }
  std::vector<ObjectSurface> objectSurfaces(const Scene&scene)const {
    std::vector<ObjectSurface> out;out.reserve(scene.regions.size());
    for(const auto&r:scene.regions){const auto&f=features_.at(r.feature_id-1);out.push_back({r,&f.mean,f.norm});}return out;
  }
  Scene scene()const {
    auto out=surfaceScene();out.objects=objects_.snapshot(objectSurfaces(out),dimension_,query_);
    for(auto&r:out.regions)r.object_id=objects_.object(r.id);
    std::map<std::pair<uint32_t,uint32_t>,uint32_t> near;
    for(const auto&e:out.relations){auto a=objects_.object(e.source),b=objects_.object(e.target);if(a && b && a!=b){auto key=ordered(a,b);near[key]=std::max(near[key],e.observations);}}
    for(const auto&[pair,count]:near)out.object_relations.push_back({pair.first,pair.second,count});return out;
  }
  ObjectTransfer transferObjectIdentity(const VoxelMap&previous,const std::vector<IdentityCorrespondence>&regions) {
    return objects_.transferIdentity(previous.objects_,regions);
  }
  const ObjectGraph&objects()const{return objects_;}
  std::vector<uint64_t> regionIndices()const {std::vector<uint64_t> out;for(const auto&s:points_)if(s.active)out.push_back(root(s.point.feature_id)?root(s.point.feature_id):s.legacy_region);return out;}
  std::vector<float> featureTable()const {std::vector<float> out;out.reserve(features_.size()*dimension_);for(const auto&f:features_)for(float v:f.mean)out.push_back(f.norm>0?v/f.norm:0);return out;}
  size_t dimension()const{return dimension_;}
  size_t featureCount()const{return features_.size();}
  size_t candidateCount()const{return candidates_.size();}
  const std::vector<uint32_t>&lastAssociations()const{return last_associations_;}
  uint32_t highestRegionId()const{return next_uid_;}
  std::vector<uint32_t> regionIds()const {std::vector<uint32_t> out;for(size_t i=0;i<features_.size();++i)if(root(i+1)==i+1)out.push_back(features_[i].uid);return out;}
  std::vector<std::pair<uint32_t,uint32_t>> takeRegionAliases(){auto out=std::move(retired_regions_);retired_regions_.clear();return out;}
  void relabelRegionIds(const std::map<uint32_t,uint32_t>&mapping,uint32_t highest) {
    std::unordered_set<uint32_t> unique;
    for(const auto&f:features_)if(!mapping.count(f.uid) || !mapping.at(f.uid) || !unique.insert(mapping.at(f.uid)).second)
      throw std::invalid_argument("Region relabeling must be complete and one-to-one");
    objects_.relabelRegions(mapping);
    for(auto&f:features_)f.uid=mapping.at(f.uid);
    auto relabel_edges=[&](auto&edges){std::decay_t<decltype(edges)> out;for(const auto &[pair,e]:edges)out[ordered(mapping.at(pair.first),mapping.at(pair.second))]=e;edges=std::move(out);};
    relabel_edges(edges_);
    for(auto&id:last_associations_)if(id && mapping.count(id))id=mapping.at(id);else id=0;
    next_uid_=highest;retired_regions_.clear();
  }
  const FusionStats &stats()const{return stats_;}
  bool featureSaturated()const{return feature_saturated_;}
  bool saturated()const{return saturated_;}
  void setQuery(const std::vector<double>&embedding) {
    if(!embedding.empty() && embedding.size()!=dimension_)throw std::invalid_argument("query_embedding dimension does not match the map encoder");
    double norm=0;for(double x:embedding){if(!std::isfinite(x))throw std::invalid_argument("Non-finite query");norm+=x*x;}
    if(!embedding.empty() && norm<1e-12)throw std::invalid_argument("Query embedding is zero");
    std::fill(query_.begin(),query_.end(),0);for(size_t i=0;i<embedding.size();++i)query_[i]=embedding[i]/std::sqrt(norm);for(auto&f:features_)updateQuery(f);
  }
private:
  static constexpr size_t missing=std::numeric_limits<size_t>::max();
  double leaf_;size_t capacity_,feature_capacity_,active_{};float cosine_,overlap_;FusionConfig config_;FusionStats stats_;
  bool saturated_{},feature_saturated_{};uint64_t frame_{};uint32_t next_uid_{};size_t dimension_;std::vector<float> query_;
  std::unordered_map<Key,size_t,Hash> lookup_;std::unordered_map<Key,std::vector<size_t>,Hash> blocks_;
  std::unordered_map<Key,Candidate,Hash> candidates_;std::vector<Observation> points_;std::vector<size_t> free_;
  std::vector<Feature> features_;ObjectGraph objects_;
  std::vector<uint32_t> last_associations_;
  std::vector<std::pair<uint32_t,uint32_t>> retired_regions_;
  std::unordered_map<Pair,Edge,PairHash> edges_;
  static Pair ordered(uint32_t a,uint32_t b){return {std::min(a,b),std::max(a,b)};}
  static void increment(uint32_t &v){if(v<std::numeric_limits<uint32_t>::max())++v;}
  uint32_t root(uint32_t id)const {while(id && features_.at(id-1).parent!=id)id=features_[id-1].parent;return id;}
  Key keyFor(const Point&p)const{return keyAt(p.x,p.y,p.z,leaf_);}
  static Key blockFor(const Point&p){return keyAt(p.x,p.y,p.z,5.);}
  static Key keyAt(double x,double y,double z,double size) {
    constexpr double limit=double(std::numeric_limits<int64_t>::max())/4;
    x=std::floor(x/size);y=std::floor(y/size);z=std::floor(z/size);
    if(std::abs(x)>limit || std::abs(y)>limit || std::abs(z)>limit)throw std::invalid_argument("Point outside voxel index range");
    return {int64_t(x),int64_t(y),int64_t(z)};
  }
  template<class F>static void neighbours(const Key&key,F callback) {for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z)callback(Key{key.x+x,key.y+y,key.z+z});}
  static Eigen::Vector3f position(const Point&p){return {p.x,p.y,p.z};}
  bool compatible(const Point&a,const Eigen::Vector3f&an,const Point&b,const Eigen::Vector3f&bn,double distance)const {
    if((position(a)-position(b)).norm()>distance)return false;
    if(an.norm()>.5 && bn.norm()>.5) {
      if(std::abs(an.dot(bn))<config_.normal_cosine)return false;
      if(std::abs((position(a)-position(b)).dot(bn))>std::min(leaf_*.5,config_.absolute_tolerance))return false;
    }
    return true;
  }
  size_t findSurface(const Key&key,const Point&p,const Eigen::Vector3f&normal,bool nearby)const {
    auto exact=lookup_.find(key);
    if(exact!=lookup_.end() && (!nearby || compatible(p,normal,points_[exact->second].point,points_[exact->second].normal,leaf_*1.75)))return exact->second;
    if(!nearby || normal.norm()<.5)return missing;
    size_t result=missing;float best=leaf_*.75;
    neighbours(key,[&](const Key&k){auto it=lookup_.find(k);if(it==lookup_.end())return;const auto&s=points_[it->second];
      float distance=(position(p)-position(s.point)).norm();
      if(s.normal.norm()>.5 && distance<best && compatible(p,normal,s.point,s.normal,best)){best=distance;result=it->second;}
    });
    return result;
  }
  bool confirmPrediction(const Key&key,Reduced&v,const FusionView&view) {
    auto found=candidates_.find(key);
    if(found==candidates_.end()) {
      float best=leaf_*.5;
      neighbours(key,[&](const Key&k){auto it=candidates_.find(k);if(it==candidates_.end())return;
        float distance=(position(v.point)-position(it->second.point)).norm();
        if(distance<best && compatible(v.point,v.normal,it->second.point,it->second.normal,best)){best=distance;found=it;}
      });
    }
    if(found==candidates_.end()) {
      if(candidates_.size()>=config_.max_candidates){++stats_.dropped_candidates;return false;}
      Candidate candidate;candidate.point=v.point;candidate.normal=v.normal;candidate.created=frame_;candidate.seen=frame_;
      found=candidates_.emplace(key,std::move(candidate)).first;
    }
    auto &candidate=found->second;candidate.seen=frame_;
    if(!compatible(v.point,v.normal,candidate.point,candidate.normal,leaf_)) {
      candidate=Candidate{};candidate.point=v.point;candidate.normal=v.normal;candidate.created=candidate.seen=frame_;
    }
    if(candidate.views.observe(view.pose.translation(),config_.view_baseline)) {
      float incoming=v.point.depth_confidence;double total=double(candidate.weight)+incoming;
      Eigen::Vector3d p=(position(candidate.point).cast<double>()*double(candidate.weight)+position(v.point).cast<double>()*double(incoming))/total;
      candidate.point.x=p.x();candidate.point.y=p.y();candidate.point.z=p.z();candidate.weight=total;
      candidate.normal+=v.normal;if(candidate.normal.norm()>1e-6)candidate.normal.normalize();
    }
    if(candidate.views.size<config_.confirmation_views)return false;
    v.point.x=candidate.point.x;v.point.y=candidate.point.y;v.point.z=candidate.point.z;v.initial_support=candidate.views.size;
    candidates_.erase(found);++stats_.promoted;return true;
  }
  void fuseGeometry(size_t index,const Reduced&v) {
    auto&s=points_[index];auto&p=s.point;float incoming=v.point.depth_confidence,old=std::min(s.geometry_weight,32.f-incoming);
    bool anchored=p.depth_source&1,measured=v.point.depth_source&1;
    if(anchored && !measured) {
      increment(p.observation_count);s.contradictions=std::max(0.f,s.contradictions-incoming);return;
    }
    if(measured && !anchored)old=0;
    double total=double(old)+incoming;
    Point next=p;Eigen::Vector3d xyz=(position(p).cast<double>()*double(old)+position(v.point).cast<double>()*double(incoming))/total;
    next.x=xyz.x();next.y=xyz.y();next.z=xyz.z();
    auto key=keyFor(next);
    if(!(key==s.key)) {
      if(!lookup_.count(key)) {
        lookup_.erase(s.key);lookup_[key]=index;s.key=key;
        if(!(blockFor(p)==blockFor(next)))blocks_[blockFor(next)].push_back(index);
        p.x=next.x;p.y=next.y;p.z=next.z;
      }
    }else {p.x=next.x;p.y=next.y;p.z=next.z;}
    p.r=std::lround((p.r*double(old)+v.point.r*double(incoming))/total);
    p.g=std::lround((p.g*double(old)+v.point.g*double(incoming))/total);
    p.b=std::lround((p.b*double(old)+v.point.b*double(incoming))/total);
    p.depth_confidence=(p.depth_confidence*old+incoming*incoming)/(old+incoming);p.depth_source|=v.point.depth_source;s.geometry_weight=old+incoming;
    s.normal=s.normal*old+v.normal*incoming;if(s.normal.norm()>1e-6)s.normal.normalize();
    increment(p.observation_count);p.label=v.point.label;s.contradictions=std::max(0.f,s.contradictions-incoming);
  }
  static void vote(Observation&s,uint32_t id,float w) {
    if(s.total+w>32){float scale=(32-w)/s.total;s.weight*=scale;s.other_weight*=scale;s.total*=scale;}s.total+=w;
    if(!s.point.feature_id || s.point.feature_id==id){s.point.feature_id=id;s.weight+=w;}
    else if(s.alternate==id)s.other_weight+=w;
    else if(w>s.other_weight){s.alternate=id;s.other_weight=w;}
    if(s.other_weight>s.weight*1.2f && s.other_weight>=1.5f){std::swap(s.point.feature_id,s.alternate);std::swap(s.weight,s.other_weight);}
    s.point.semantic_confidence=s.weight/std::max(s.total,1e-6f);
  }
  static uint64_t dominant(const Reduced&v){uint64_t id=0;size_t count=0;for(const auto &[r,n]:v.regions)if(n>count){count=n;id=r;}return id;}
  float dot(const Feature&f,const float*input)const {float out=0;for(int d=0;d<dimension_;++d)out+=f.mean[d]*input[d];return f.norm>0?out/f.norm:0;}
  float featureSimilarity(uint32_t a,uint32_t b)const {const auto&f=features_[a-1];const auto&g=features_[b-1];return g.norm>0?dot(f,g.mean.data())/g.norm:0;}
  void updateQuery(Feature&f){f.query=0;if(f.norm>0)for(int d=0;d<dimension_;++d)f.query+=f.mean[d]*query_[d]/f.norm;}
  void updateEdges(const std::unordered_set<size_t>&touched,const FusionView*view) {
    for(auto index:touched) {
      const auto&s=points_[index];auto id=root(s.point.feature_id);if(!id || !features_[id-1].qualified)continue;
      for(auto offset:std::array<Key,6>{{{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}}}) {
        auto found=lookup_.find({s.key.x+offset.x,s.key.y+offset.y,s.key.z+offset.z});if(found==lookup_.end())continue;
        const auto&other=points_[found->second];auto second=root(other.point.feature_id);
        if(!second || second==id || !features_[second-1].qualified || (position(s.point)-position(other.point)).norm()>leaf_*1.75)continue;
        auto pair=ordered(features_[id-1].uid,features_[second-1].uid);
        if(edges_.size()>=config_.max_edges && !edges_.count(pair))continue;
        auto&e=edges_[pair];if(e.frame!=frame_) {
          if(!view || e.views.observe(view->pose.translation(),config_.view_baseline)){increment(e.observations);e.novel_frame=frame_;}
          e.frame=frame_;
        }
        if(e.normal_frame!=frame_ && e.novel_frame==frame_ && s.normal.norm()>.5 && other.normal.norm()>.5 &&
           compatible(s.point,s.normal,other.point,other.normal,leaf_*1.75))
          {increment(e.normal_observations);e.normal_frame=frame_;}
      }
    }
  }
  void observeVisibility(const FusionView&view,std::vector<std::map<uint32_t,size_t>>&overlaps,std::unordered_map<uint32_t,size_t>&support) {
    if(view.depth.empty())return;
    cv::Mat zbuffer(view.depth.size(),CV_32FC1,cv::Scalar(std::numeric_limits<float>::infinity()));
    cv::Mat ids=cv::Mat::zeros(view.depth.size(),CV_32SC1);std::vector<cv::Point> pixels;
    auto camera_from_world=view.pose.inverse();Eigen::Vector3d minimum=view.pose.translation(),maximum=minimum;
    for(int x:{0,view.depth.cols-1})for(int y:{0,view.depth.rows-1}) {
      Eigen::Vector3d p=view.pose*Eigen::Vector3d((x-view.cx)*view.max_depth/view.fx,(y-view.cy)*view.max_depth/view.fy,view.max_depth);
      minimum=minimum.cwiseMin(p);maximum=maximum.cwiseMax(p);
    }
    auto low=keyAt(minimum.x(),minimum.y(),minimum.z(),5.),high=keyAt(maximum.x(),maximum.y(),maximum.z(),5.);
    auto visit=[&](const std::vector<size_t>&indices) {
      for(auto index:indices) {
        auto&s=points_[index];if(!s.active || s.visible_frame==frame_)continue;s.visible_frame=frame_;
        Eigen::Vector3d p=camera_from_world*position(s.point).cast<double>();if(p.z()<=0 || p.z()>view.max_depth)continue;
        int u=std::lround(view.fx*p.x()/p.z()+view.cx),v=std::lround(view.fy*p.y()/p.z()+view.cy);
        if(u<0 || v<0 || u>=view.depth.cols || v>=view.depth.rows)continue;
        float depth=view.depth.at<float>(v,u),weight=view.weight.at<float>(v,u);
        if(!std::isfinite(depth)||depth<=0 || weight<=0)continue;
        double residual=p.z()-depth,tolerance=config_.absolute_tolerance+config_.relative_tolerance*depth;
        if(residual < -tolerance) {
          if(!(view.source.at<uint8_t>(v,u)&1) && !view.independent)continue;
          s.contradictions+=(view.source.at<uint8_t>(v,u)&1)?1.f:std::min(weight,.25f);
          if(s.contradictions>=config_.contradiction_limit){lookup_.erase(s.key);s.active=false;free_.push_back(index);--active_;++stats_.contradicted;}
          continue;
        }
        if(std::abs(residual)>tolerance)continue; // Occluded geometry is retained.
        s.contradictions=std::max(0.f,s.contradictions-weight);
        auto id=root(s.point.feature_id);if(!id)continue;
        if(p.z()<zbuffer.at<float>(v,u)) {
          if(!std::isfinite(zbuffer.at<float>(v,u)))pixels.emplace_back(u,v);
          zbuffer.at<float>(v,u)=p.z();ids.at<int32_t>(v,u)=id;
        }
      }
    };
    double volume=double(high.x-low.x+1)*double(high.y-low.y+1)*double(high.z-low.z+1);
    if(volume<std::min(100000.,double(blocks_.size())*4)) {
      for(auto x=low.x;x<=high.x;++x)for(auto y=low.y;y<=high.y;++y)for(auto z=low.z;z<=high.z;++z) {
        auto block=blocks_.find({x,y,z});if(block!=blocks_.end())visit(block->second);
      }
    }else for(const auto &[key,indices]:blocks_) {
      if(key.x>=low.x && key.x<=high.x && key.y>=low.y && key.y<=high.y && key.z>=low.z && key.z<=high.z)visit(indices);
    }
    for(const auto&pixel:pixels) {
      auto id=uint32_t(ids.at<int32_t>(pixel));++support[id];
      if(!view.regions.empty()) {auto r=view.regions.at<uint16_t>(pixel);if(r && r<=overlaps.size())++overlaps[r-1][id];}
    }
  }
};
}
