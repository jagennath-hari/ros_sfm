#pragma once
#include "sfm/fusion_types.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>

namespace sfm {
struct ObjectSurface {SceneRegion region;const std::vector<float>*feature{};float norm{};};
// A separate, reversible object layer. Surface features and geometry are never
// welded together by an object association. Replay rebuilds these votes too.
class ObjectGraph {
  using Pair=std::pair<uint32_t,uint32_t>;
  struct Link {int balance{};bool active{};ViewSupport positive,negative;};
  std::map<Pair,Link> links_;
  std::map<uint32_t,uint32_t> owners_;
  uint32_t next_{};uint64_t merges_{},splits_{},dropped_{};
  static Pair pair(uint32_t a,uint32_t b){return std::minmax(a,b);}
  uint32_t fresh(){if(next_==std::numeric_limits<uint32_t>::max())throw std::runtime_error("Object ID range exhausted");return ++next_;}
  static ObjectTransfer summarize(const std::map<Pair,uint64_t>&votes,const std::map<uint32_t,uint32_t>&mapping) {
    ObjectTransfer out;std::map<uint32_t,std::set<uint32_t>> before,after;
    for(const auto&[key,count]:votes){auto current=mapping.at(key.first);out.correspondences.push_back({key.second,current,count});before[key.second].insert(current);after[current].insert(key.second);}
    for(const auto&[id,targets]:before)out.splits+=targets.size()>1;
    for(const auto&[id,sources]:after)out.merges+=sources.size()>1;
    return out;
  }
  ObjectTransfer assign(const std::map<uint32_t,uint32_t>&components,const std::map<Pair,uint64_t>&votes) {
    struct Vote {uint32_t group,old;uint64_t count;};std::vector<Vote> ranked;
    for(const auto&[key,count]:votes)ranked.push_back({key.first,key.second,count});
    std::sort(ranked.begin(),ranked.end(),[](const auto&a,const auto&b){if(a.count!=b.count)return a.count>b.count;return std::tie(a.old,a.group)<std::tie(b.old,b.group);});
    std::map<uint32_t,uint32_t> mapping;std::set<uint32_t> used;
    for(const auto&v:ranked)if(!mapping.count(v.group) && used.insert(v.old).second)mapping[v.group]=v.old;
    for(const auto&[region,group]:components)if(!mapping.count(group))mapping[group]=fresh();
    auto transfer=summarize(votes,mapping);
    for(const auto&[region,group]:components)owners_[region]=mapping.at(group);
    return transfer;
  }
public:
  void ensure(uint32_t region){if(!owners_.count(region))owners_[region]=fresh();}
  uint32_t object(uint32_t region)const{auto it=owners_.find(region);return it==owners_.end()?0:it->second;}
  uint64_t merges()const{return merges_;}uint64_t splits()const{return splits_;}
  uint64_t dropped()const{return dropped_;}
  size_t pending()const{return std::count_if(links_.begin(),links_.end(),[](const auto&v){return !v.second.active;});}
  template<class Similarity>
  void observe(const std::map<uint32_t,std::set<size_t>>&masks,const std::set<Pair>&adjacent,
               const Eigen::Vector3d&position,const FusionConfig&config,Similarity similarity) {
    std::map<size_t,std::vector<uint32_t>> grouped;
    for(const auto&[id,labels]:masks)if(labels.size()==1)grouped[*labels.begin()].push_back(id);
    std::set<Pair> positive;
    for(const auto&[mask,ids]:grouped)for(size_t a=0;a<ids.size();++a)for(size_t b=a+1;b<ids.size();++b) {
      auto key=pair(ids[a],ids[b]);
      if(adjacent.count(key) && similarity(key.first,key.second)>=config.object_cosine)positive.insert(key);
    }
    for(const auto&key:positive) {
      if(links_.count(key) || links_.size()<config.max_edges)links_.try_emplace(key);
      else ++dropped_;
    }
    for(auto&[key,link]:links_) {
      if(positive.count(key)) {
        if(!link.positive.observe(position,config.view_baseline))continue;
        link.balance=std::min(link.balance+1,8);
        if(!link.active && link.positive.size>=config.object_confirmation_views && link.balance>=config.object_confirmation_views) {
          link.active=true;link.negative=ViewSupport{};
        }
      }else {
        auto a=masks.find(key.first),b=masks.find(key.second);
        // Ambiguous/missing observations are not evidence of separation.
        if(a==masks.end() || b==masks.end() || a->second.size()!=1 || b->second.size()!=1 || *a->second.begin()==*b->second.begin())continue;
        if(!link.negative.observe(position,config.view_baseline))continue;
        link.balance=std::max(link.balance-1,-8);
        if(link.active && link.negative.size>=config.object_confirmation_views && link.balance<=0) {
          link.active=false;link.positive=ViewSupport{};
        }
      }
    }
  }
  template<class Mapping>void relabelRegions(const Mapping&mapping) {
    std::map<uint32_t,uint32_t> owners;std::map<Pair,Link> links;
    for(const auto&[region,id]:owners_)if(mapping.count(region)) {
      auto key=mapping.at(region);auto found=owners.find(key);
      if(found==owners.end() || id<found->second)owners[key]=id;
    }
    for(const auto&[key,link]:links_)if(mapping.count(key.first) && mapping.count(key.second)) {
      auto a=mapping.at(key.first),b=mapping.at(key.second);if(a==b)continue;
      auto k=pair(a,b);auto found=links.find(k);
      if(found==links.end() || link.balance>found->second.balance)links[k]=link;
    }
    owners_=std::move(owners);links_=std::move(links);
  }
  void reconcile(const std::vector<ObjectSurface>&surfaces,const FusionConfig&config,double maximum_gap=.2) {
    std::map<uint32_t,uint32_t> parent;std::map<uint32_t,Eigen::Vector3d> low,high;
    std::map<uint32_t,std::vector<double>> means;std::map<uint32_t,const ObjectSurface*> by_id;
    for(const auto&s:surfaces){auto id=s.region.id;ensure(id);parent[id]=id;low[id]=s.region.minimum;high[id]=s.region.maximum;by_id[id]=&s;
      auto&mean=means[id];mean.resize(s.feature->size());for(size_t d=0;d<mean.size();++d)mean[d]=s.norm>1e-8?(*s.feature)[d]/s.norm:0;}
    auto root=[&](uint32_t id){while(parent.at(id)!=id)id=parent.at(id);return id;};
    std::vector<std::pair<Pair,const Link*>> ranked;
    for(const auto&[key,link]:links_)if(link.active && parent.count(key.first) && parent.count(key.second))ranked.push_back({key,&link});
    std::sort(ranked.begin(),ranked.end(),[](const auto&a,const auto&b){if(a.second->balance!=b.second->balance)return a.second->balance>b.second->balance;return a.first<b.first;});
    for(const auto&[key,link]:ranked) {
      auto a=root(key.first),b=root(key.second);if(a==b)continue;
      const auto&first=by_id.at(key.first)->region;const auto&second=by_id.at(key.second)->region;
      auto gap=first.minimum.cwiseMax(second.minimum)-first.maximum.cwiseMin(second.maximum);
      if(gap.cwiseMax(0).norm()>maximum_gap)continue;
      double aa=0,bb=0,ab=0;for(size_t d=0;d<means[a].size();++d){aa+=means[a][d]*means[a][d];bb+=means[b][d]*means[b][d];ab+=means[a][d]*means[b][d];}
      if(aa<1e-12 || bb<1e-12 || ab/std::sqrt(aa*bb)<config.object_cosine)continue;
      auto minimum=low.at(a).cwiseMin(low.at(b)).eval(),maximum=high.at(a).cwiseMax(high.at(b)).eval();
      if((maximum-minimum).norm()>config.object_max_extent)continue;
      parent[b]=a;low[a]=minimum;high[a]=maximum;for(size_t d=0;d<means[a].size();++d)means[a][d]+=means[b][d];
    }
    std::map<uint32_t,uint32_t> components;std::map<Pair,uint64_t> votes;
    for(const auto&s:surfaces){auto id=s.region.id;components[id]=root(id);votes[{root(id),owners_.at(id)}]+=s.region.voxel_count;}
    auto transfer=assign(components,votes);merges_+=transfer.merges;splits_+=transfer.splits;
    // Keep only visible/qualified regions in an object snapshot. Unqualified
    // feature entries are ensured again when they become supported.
    std::map<uint32_t,uint32_t> alive;
    for(const auto&[id,group]:components)alive[id]=owners_.at(id);owners_=std::move(alive);
    for(auto it=links_.begin();it!=links_.end();)if(!parent.count(it->first.first) || !parent.count(it->first.second))it=links_.erase(it);else ++it;
  }
  ObjectTransfer transferIdentity(const ObjectGraph&previous,const std::vector<IdentityCorrespondence>&regions) {
    std::map<uint32_t,uint32_t> components=owners_;std::map<Pair,uint64_t> votes;
    for(const auto&r:regions){auto newer=object(r.current),older=previous.object(r.previous);if(newer && older)votes[{newer,older}]+=r.observations;}
    next_=std::max(next_,previous.next_);return assign(components,votes);
  }
  std::vector<SceneObject> snapshot(const std::vector<ObjectSurface>&surfaces,size_t dimension,const std::vector<float>&query)const {
    std::map<uint32_t,SceneObject> objects;
    for(const auto&s:surfaces) {
      auto id=object(s.region.id);if(!id || s.norm<1e-8)continue;auto&out=objects[id];const auto&r=s.region;
      if(!out.voxel_count){out.id=id;out.minimum=r.minimum;out.maximum=r.maximum;out.embedding.assign(dimension,0);}
      out.minimum=out.minimum.cwiseMin(r.minimum);out.maximum=out.maximum.cwiseMax(r.maximum);
      out.centroid+=r.centroid*r.voxel_count;out.voxel_count+=r.voxel_count;out.observations=std::max(out.observations,r.observations);
      out.agreement+=r.agreement*r.voxel_count;out.depth_weight+=r.depth_weight*r.voxel_count;out.regions.push_back(r.id);
      double w=std::min(r.observations,32u)*std::max(r.agreement,.05f);
      for(size_t d=0;d<dimension;++d)out.embedding[d]+=(*s.feature)[d]/s.norm*w;
    }
    std::vector<SceneObject> out;
    for(auto&[id,o]:objects) {
      o.centroid/=o.voxel_count;o.agreement/=o.voxel_count;o.depth_weight/=o.voxel_count;
      double norm=0;for(auto v:o.embedding)norm+=double(v)*v;norm=std::sqrt(norm);
      for(size_t d=0;d<dimension;++d){o.embedding[d]=norm>1e-12?o.embedding[d]/norm:0;if(!query.empty())o.query_score+=o.embedding[d]*query[d];}
      o.feature_id=out.size()+1;out.push_back(std::move(o));
    }
    return out;
  }
};
}
