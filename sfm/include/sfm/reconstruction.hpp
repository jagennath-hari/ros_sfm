#pragma once
#include "sfm/mapping.hpp"
#include "sfm/depth_consistency.hpp"
#include "sfm/observation_journal.hpp"
#include <memory>

namespace sfm {
using RegionAliases=std::map<uint32_t,uint32_t>;
inline uint32_t canonicalRegion(uint32_t id,const RegionAliases&aliases) {
  for(size_t i=0;i<=aliases.size();++i){auto found=aliases.find(id);if(found==aliases.end())return id;id=found->second;}
  throw std::runtime_error("Region alias cycle");
}
inline void collectAliases(VoxelMap&map,RegionAliases&aliases) {
  for(const auto &[from,to]:map.takeRegionAliases()) {auto target=canonicalRegion(to,aliases);if(from!=target)aliases[from]=target;}
}
struct ReconstructionConfig {
  double leaf{.1},minimum{.1},maximum{30.};size_t capacity{1000000},feature_capacity{100000};
  size_t dimension{512};
  int stride{4};float cosine{.8},overlap{.25};FusionConfig fusion;
};
inline void fuseObservation(VoxelMap&map,DepthConsistency&gate,const ObservationRecord&record,
                            const Eigen::Isometry3d&pose,const ReconstructionConfig&config) {
  if(record.embedding_dimension!=config.dimension)throw std::invalid_argument("Cached encoder dimension differs from reconstruction");
  FusionView view{pose,record.depth,record.weight,record.source,record.regions,record.fx,record.fy,record.cx,record.cy,config.maximum};
  view.stamp=record.stamp*1e-9;auto filtered=gate.filter(view,record.prediction);
  view.weight=filtered.weight;view.regions=filtered.regions;view.independent=filtered.independent;
  std::vector<uint16_t> observed;std::vector<Eigen::Vector3f> normals;
  auto local=project(record.bgr,record.depth,record.labels,record.fx,record.fy,record.cx,record.cy,
    config.stride,config.minimum,config.maximum,pose,filtered.regions,record.regions.empty()?nullptr:&observed,
    filtered.weight,record.source,filtered.normals,&normals);
  std::vector<uint64_t> regions(observed.begin(),observed.end());map.integrate(local,regions,record.embeddings,record.confidence,&view,normals);
}
struct ReplayProduct {
  std::unique_ptr<VoxelMap> map;std::unique_ptr<DepthConsistency> gate;PoseField field;
  std::vector<TimedPose> trajectory;RegionAliases aliases;
  std::vector<std::vector<uint32_t>> assignments;
  std::map<std::pair<uint32_t,uint32_t>,uint64_t> provenance;
  size_t count{};
};
inline void replayObservation(ReplayProduct&result,const ObservationRecord&record,const ReconstructionConfig&config,const std::vector<uint32_t>*prior=nullptr) {
  auto pose=result.field.apply(record.stamp,record.original_pose);fuseObservation(*result.map,*result.gate,record,pose,config);
  collectAliases(*result.map,result.aliases);
  const auto&associated=result.map->lastAssociations();const auto&previous=prior?*prior:record.prior_regions;
  std::set<std::pair<uint32_t,uint32_t>> seen;
  for(size_t i=0;i<std::min(associated.size(),previous.size());++i)if(associated[i] && previous[i])seen.emplace(associated[i],previous[i]);
  for(const auto&pair:seen)++result.provenance[pair];
  result.assignments.push_back(associated);result.trajectory.push_back({record.stamp,pose});++result.count;
}
inline ReplayProduct rebuildObservations(const std::vector<ObservationJournal::Entry>&entries,PoseField field,ReconstructionConfig config,
                                        const std::vector<std::vector<uint32_t>>&lineage={}) {
  ReplayProduct out;out.field=std::move(field);
  out.map=std::make_unique<VoxelMap>(config.leaf,config.capacity,config.feature_capacity,config.cosine,config.overlap,config.fusion,config.dimension);
  out.gate=std::make_unique<DepthConsistency>(config.fusion);
  if(!lineage.empty() && lineage.size()!=entries.size())throw std::invalid_argument("Observation lineage and journal lengths differ");
  for(size_t i=0;i<entries.size();++i)replayObservation(out,ObservationJournal::read(entries[i]),config,lineage.empty()?nullptr:&lineage[i]);
  out.map->maintain();collectAliases(*out.map,out.aliases);return out;
}
struct RegionCorrespondence {uint32_t previous{},current{};uint64_t observations{};};
struct IdentityTransfer {std::vector<RegionCorrespondence> correspondences;RegionAliases aliases;size_t merges{},splits{};};
inline IdentityTransfer preserveRegionIdentity(ReplayProduct&rebuilt,const VoxelMap&previous,const RegionAliases&old_aliases) {
  rebuilt.map->maintain();collectAliases(*rebuilt.map,rebuilt.aliases);
  auto old_ids=previous.regionIds(),new_ids=rebuilt.map->regionIds();std::unordered_set<uint32_t> old(old_ids.begin(),old_ids.end()),current(new_ids.begin(),new_ids.end());
  std::map<std::pair<uint32_t,uint32_t>,uint64_t> votes;
  for(const auto &[pair,count]:rebuilt.provenance) {
    auto newer=canonicalRegion(pair.first,rebuilt.aliases),older=canonicalRegion(pair.second,old_aliases);
    if(current.count(newer) && old.count(older))votes[{newer,older}]+=count;
  }
  struct Match {uint32_t newer,older;uint64_t count;};std::vector<Match> ranked;
  for(const auto&[pair,count]:votes)ranked.push_back({pair.first,pair.second,count});
  std::sort(ranked.begin(),ranked.end(),[](const auto&a,const auto&b){if(a.count!=b.count)return a.count>b.count;return std::tie(a.older,a.newer)<std::tie(b.older,b.newer);});
  std::map<uint32_t,uint32_t> mapping;std::unordered_set<uint32_t> used;
  for(const auto&m:ranked)if(!mapping.count(m.newer) && !used.count(m.older)){mapping[m.newer]=m.older;used.insert(m.older);}
  uint32_t next=previous.highestRegionId();
  for(auto id:new_ids)if(!mapping.count(id)){if(next==std::numeric_limits<uint32_t>::max())throw std::runtime_error("Region identity range exhausted");mapping[id]=++next;}
  IdentityTransfer report;std::map<uint32_t,std::set<uint32_t>> before_to_after,after_to_before;
  for(const auto&[pair,count]:votes){auto id=mapping.at(pair.first);report.correspondences.push_back({pair.second,id,count});before_to_after[pair.second].insert(id);after_to_before[id].insert(pair.second);}
  for(const auto &[id,targets]:before_to_after) {
    if(targets.size()>1)++report.splits;
    else if(!used.count(id) && *targets.begin()!=id)report.aliases[id]=*targets.begin();
  }
  for(const auto&[id,sources]:after_to_before)if(sources.size()>1)++report.merges;
  for(auto&frame:rebuilt.assignments)for(auto&id:frame) {
    auto root=canonicalRegion(id,rebuilt.aliases);id=root && mapping.count(root)?mapping.at(root):0;
  }
  rebuilt.map->relabelRegionIds(mapping,next);return report;
}
}
