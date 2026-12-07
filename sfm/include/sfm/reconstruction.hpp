#pragma once
#include "sfm/mapping.hpp"
#include "sfm/observation_geometry.hpp"
#include "sfm/observation_journal.hpp"
#include "sfm/observation_prefetch.hpp"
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
  int stride{4};float cosine{.8},overlap{.25};FusionConfig fusion;bool cuda_geometry{false};
  size_t prefetch_frames{2},prefetch_bytes{64u<<20};
};
inline void fuseObservation(VoxelMap&map,ObservationGeometry&gate,const ObservationRecord&record,
                            const Eigen::Isometry3d&pose,const ReconstructionConfig&config) {
  if(record.embedding_dimension!=config.dimension)throw std::invalid_argument("Cached encoder dimension differs from reconstruction");
  auto prepared=gate.prepare(record,pose,config.stride,config.minimum,config.maximum);
  integrateObservation(map,record,prepared);
}
struct ReplayProduct {
  std::unique_ptr<VoxelMap> map;std::unique_ptr<ObservationGeometry> gate;PoseField field;
  std::vector<TimedPose> trajectory;RegionAliases aliases;
  std::vector<std::vector<uint32_t>> assignments;
  std::map<std::pair<uint32_t,uint32_t>,uint64_t> provenance;
  size_t count{};
};
inline void replayObservation(ReplayProduct&result,const ObservationRecord&record,const ReconstructionConfig&config,
                              const std::vector<uint32_t>*prior=nullptr,ReplayControl*control=nullptr) {
  if(record.embedding_dimension!=config.dimension)throw std::invalid_argument("Cached encoder dimension differs from reconstruction");
  if(control){control->checkpoint();control->stage("geometry");}
  const auto begin=std::chrono::steady_clock::now();
  auto pose=result.field.apply(record.stamp,record.original_pose);
  auto geometry=result.gate->prepare(record,pose,config.stride,config.minimum,config.maximum);
  const auto prepared=std::chrono::steady_clock::now();
  if(control){control->checkpoint();control->stage("fusing");}
  integrateObservation(*result.map,record,geometry);
  const auto fused=std::chrono::steady_clock::now();
  if(control)control->checkpoint();
  collectAliases(*result.map,result.aliases);
  const auto&associated=result.map->lastAssociations();const auto&previous=prior?*prior:record.prior_regions;
  std::set<std::pair<uint32_t,uint32_t>> seen;
  for(size_t i=0;i<std::min(associated.size(),previous.size());++i)if(associated[i] && previous[i])seen.emplace(associated[i],previous[i]);
  for(const auto&pair:seen)++result.provenance[pair];
  result.assignments.push_back(associated);result.trajectory.push_back({record.stamp,pose});++result.count;
  if(control)control->observation(result.count,std::chrono::duration<double>(prepared-begin).count(),std::chrono::duration<double>(fused-prepared).count());
}
inline void replayObservations(ReplayProduct&out,const std::vector<ObservationJournal::Entry>&entries,const ReconstructionConfig&config,
                               const std::vector<std::vector<uint32_t>>&lineage={},std::shared_ptr<ReplayControl>control={},bool finalize=true) {
  if(out.count>entries.size() || (!lineage.empty() && lineage.size()!=entries.size()))throw std::invalid_argument("Observation lineage and journal lengths differ");
  if(control){control->checkpoint();control->total(entries.size());control->stage("reading",true);}
  {
    ObservationPrefetch reader(entries,out.count,config.prefetch_frames,config.prefetch_bytes,control);
    while(out.count<entries.size()) {
      if(control){control->checkpoint();control->stage("reading");}
      auto record=reader.next();
      replayObservation(out,record,config,lineage.empty()?nullptr:&lineage[out.count],control.get());
    }
  } // Reader is joined before a result is handed to the live mapper.
  if(control){control->checkpoint();control->stage("finalizing",true);}
  auto started=std::chrono::steady_clock::now();
  if(finalize){out.map->maintain();collectAliases(*out.map,out.aliases);}
  if(control){control->finalization(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count());control->checkpoint();control->stage("ready",true);}
}
inline ReplayProduct rebuildObservations(const std::vector<ObservationJournal::Entry>&entries,PoseField field,ReconstructionConfig config,
                                        const std::vector<std::vector<uint32_t>>&lineage={},std::shared_ptr<ReplayControl>control={}) {
  if(control)control->checkpoint();
  ReplayProduct out;out.field=std::move(field);
  out.map=std::make_unique<VoxelMap>(config.leaf,config.capacity,config.feature_capacity,config.cosine,config.overlap,config.fusion,config.dimension);
  out.gate=std::make_unique<ObservationGeometry>(config.fusion,config.cuda_geometry);
  replayObservations(out,entries,config,lineage,std::move(control));return out;
}
using RegionCorrespondence=IdentityCorrespondence;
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
