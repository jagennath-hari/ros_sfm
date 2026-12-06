#include "sfm_perception/frame.hpp"
#include "sfm_perception/kernels.hpp"
#include "tensorrt.hpp"
#include "sfm_perception/depth.hpp"
#include <NvInfer.h>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <algorithm>
#include <stdexcept>

namespace sfm_perception {
void check(cudaError_t status,const char *operation) {
  if(status!=cudaSuccess) throw std::runtime_error(std::string(operation)+": "+cudaGetErrorString(status));
}
using detail::Buffer;
using detail::Stream;
using detail::Engine;
Storage::Storage(int w,int h,int n,int d):width(w),height(h),capacity(n),count(0),dimension(d) {
  try {
    check(cudaMalloc(reinterpret_cast<void **>(&regions),size_t(w)*h*sizeof(uint16_t)),"allocate region slot");
    check(cudaMalloc(reinterpret_cast<void **>(&embeddings),size_t(n)*d*sizeof(float)),"allocate embedding slot");
    check(cudaMalloc(reinterpret_cast<void **>(&confidence),size_t(n)*sizeof(float)),"allocate confidence slot");
    check(cudaEventCreateWithFlags(&ready,cudaEventDisableTiming),"create frame fence");
  } catch(...) { if(regions) cudaFree(regions); if(embeddings) cudaFree(embeddings); if(confidence) cudaFree(confidence); throw; }
}
Storage::~Storage() {
  if(ready) { cudaEventSynchronize(ready); cudaEventDestroy(ready); }
  cudaFree(regions); cudaFree(embeddings); cudaFree(confidence);
}
HostFrame download(const Frame &frame,bool include_regions) {
  const auto &s=*frame.gpu;
  check(cudaEventSynchronize(s.ready),"wait for feature frame");
  HostFrame result{include_regions?cv::Mat(s.height,s.width,CV_16UC1):cv::Mat{},
                   std::vector<float>(size_t(s.count)*s.dimension),std::vector<float>(s.count)};
  if(include_regions)check(cudaMemcpy(result.regions.data,s.regions,size_t(s.width)*s.height*sizeof(uint16_t),cudaMemcpyDeviceToHost),"download final region indices for CPU mapper");
  if(s.count) {
    check(cudaMemcpy(result.embeddings.data(),s.embeddings,result.embeddings.size()*sizeof(float),cudaMemcpyDeviceToHost),"download final region features");
    check(cudaMemcpy(result.confidence.data(),s.confidence,s.count*sizeof(float),cudaMemcpyDeviceToHost),"download final region confidence");
  }
  return result;
}
struct Pipeline::Impl {
  std::filesystem::path root;
  YAML::Node manifest;
  Engine vision,sam,encoder;
  Stream stream;
  Buffer image,bounds,points,labels,masks,quality,presence,bits,areas,scores,candidate_confidence,selected,selected_count;
  std::vector<std::shared_ptr<Storage>> pool;
  int width{},height{},size{},mask_width{},mask_height{},batch{},grid{},max_regions{},candidates{},dimension{},encoder_size{};
  float qt{},st{},nms{},max_fraction{};int min_area{};
  explicit Impl(const std::string &bundle):root(bundle),manifest(YAML::LoadFile((root/"manifest.yaml").string())),
    vision(root/"sam3_vision.engine"),
    sam(root/"sam3_decoder.engine",{"fpn_0","fpn_1","fpn_2","point_coords","point_labels","mask_logits","quality","object_presence"}),
    encoder(root/"siglip_image.engine",{"embeddings"}) {
    if(manifest["schema_version"].as<int>()!=4 || manifest["precision"].as<std::string>()!="fp16")
      throw std::runtime_error("Expected SAM3/SigLIP 2 FP16 bundle schema 4; run prepare-models");
    dimension=manifest["embedding_dim"].as<int>();encoder_size=manifest["encoder_size"].as<int>();
    if(dimension!=768 || encoder_size!=256 || manifest["encoder_family"].as<std::string>()!="siglip2")throw std::runtime_error("Unsupported region encoder contract");
    batch=manifest["batch_size"].as<int>();grid=manifest["points_per_side"].as<int>();
    max_regions=manifest["max_regions"].as<int>();size=manifest["sam_size"].as<int>();
    mask_width=manifest["mask_width"].as<int>();mask_height=manifest["mask_height"].as<int>();
    qt=manifest["quality_threshold"].as<float>();st=manifest["stability_threshold"].as<float>();
    nms=manifest["nms_threshold"].as<float>();min_area=manifest["min_mask_area"].as<int>();max_fraction=manifest["max_mask_fraction"].as<float>();
    if(batch<1 || batch>16 || grid<1 || grid>16 || grid*grid%batch || max_regions<1 || max_regions>128 || max_regions%batch ||
       size!=1008 || mask_width!=288 || mask_height!=288 || manifest["masks_per_point"].as<int>()!=3 ||
       !(qt>0 && qt<1 && st>0 && st<1 && nms>0 && nms<1 && max_fraction>0 && max_fraction<1) || min_area<1)
      throw std::runtime_error("Invalid automatic proposal dimensions/settings");
    candidates=grid*grid*3;
    vision.shape("pixel_values",{1,3,size,size});sam.shape("point_coords",{batch,1,2});sam.shape("point_labels",{batch,1});
    for(int i=0;i<3;++i) {
      auto name="fpn_"+std::to_string(i);
      auto a=vision.engine->getTensorShape(name.c_str()),b=sam.engine->getTensorShape(name.c_str());
      if(a.nbDims!=4 || b.nbDims!=4)throw std::runtime_error("Expected four-dimensional FPN");
      for(int j=0;j<4;++j)if(a.d[j]!=b.d[j])throw std::runtime_error("Vision/decoder FPN mismatch");
      sam.bind(name.c_str(),vision.get(name)); // Shared encoder allocation; same CUDA stream.
    }
    sam.shape("mask_logits",{batch,3,mask_height,mask_width});sam.shape("quality",{batch,3});sam.shape("object_presence",{batch,1});
    encoder.shape("crops",{batch,3,encoder_size,encoder_size});encoder.shape("embeddings",{batch,dimension});
    std::vector<float> coords(grid*grid*2);std::vector<int64_t> point_labels(batch,1);
    for(int y=0;y<grid;++y)for(int x=0;x<grid;++x){int p=y*grid+x;coords[p*2]=(x+.5f)*size/grid;coords[p*2+1]=(y+.5f)*size/grid;}
    points.allocate(coords.size()*sizeof(float));labels.allocate(batch*sizeof(int64_t));
    check(cudaMemcpy(points.data,coords.data(),coords.size()*sizeof(float),cudaMemcpyHostToDevice),"upload point grid");
    check(cudaMemcpy(labels.data,point_labels.data(),batch*sizeof(int64_t),cudaMemcpyHostToDevice),"upload point labels");
    sam.bind("point_labels",labels.data);
    masks.allocate(size_t(candidates)*mask_width*mask_height*sizeof(float));quality.allocate(candidates*sizeof(float));presence.allocate(grid*grid*sizeof(float));
    bits.allocate(size_t(candidates)*((mask_width*mask_height+31)/32)*sizeof(uint32_t));areas.allocate(candidates*sizeof(int));
    scores.allocate(candidates*sizeof(float));candidate_confidence.allocate(candidates*sizeof(float));
    selected.allocate(max_regions*sizeof(int));selected_count.allocate(sizeof(int));bounds.allocate(max_regions*4*sizeof(int));
  }
  ~Impl(){cudaStreamSynchronize(stream.value);}
};
Pipeline::Pipeline(const std::string &bundle):impl_(std::make_unique<Impl>(bundle)){}
Pipeline::~Pipeline()=default;
std::unique_ptr<Frame> Pipeline::infer(sensor_msgs::msg::Image::ConstSharedPtr rgb,std::shared_ptr<const DepthFrame> depth) {
  auto &p=*impl_;
  if(rgb->encoding!="bgr8" || !rgb->width || !rgb->height || rgb->width>8192 || rgb->height>8192 ||
     rgb->step<rgb->width*3 || rgb->data.size()<size_t(rgb->step)*rgb->height)
    throw std::runtime_error("Expected valid bgr8 image");
  if(p.pool.empty()) {
    p.width=int(rgb->width);p.height=int(rgb->height);p.image.allocate(size_t(p.width)*p.height*3);
    for(int i=0;i<3;++i){auto slot=std::make_shared<Storage>(p.width,p.height,p.max_regions,p.dimension);slot->embedding_model=p.manifest["embedding_model"].as<std::string>();p.pool.push_back(std::move(slot));}
  }
  if(int(rgb->width)!=p.width || int(rgb->height)!=p.height)throw std::runtime_error("Image dimensions changed");
  std::shared_ptr<Storage> slot;
  for(auto &candidate:p.pool)if(candidate.use_count()==1){slot=candidate;break;}
  if(!slot)return {};
  const auto s=p.stream.value;
  const uint8_t *device_rgb=p.image.as<uint8_t>();
  if(depth) {
    if(depth->gpu->width!=p.width || depth->gpu->height!=p.height)throw std::runtime_error("Depth/RGB dimensions differ");
    check(cudaStreamWaitEvent(s,depth->gpu->ready,0),"wait for shared depth RGB");device_rgb=depth->gpu->bgr;
  } else check(cudaMemcpy2DAsync(p.image.data,size_t(p.width)*3,rgb->data.data(),rgb->step,size_t(p.width)*3,p.height,cudaMemcpyHostToDevice,s),"upload RGB boundary");
  check(cudaMemsetAsync(slot->confidence,0,p.max_regions*sizeof(float),s),"clear region confidence");
  check(cudaMemsetAsync(p.selected.data,255,p.max_regions*sizeof(int),s),"clear selected masks");
  check(cudaMemsetAsync(p.selected_count.data,0,sizeof(int),s),"clear selected count");
  resizeNormalize(device_rgb,p.width,p.height,static_cast<float *>(p.vision.get("pixel_values")),p.size,p.size,s);
  p.vision.enqueue(s); // Exactly one encoder pass, reused by all point batches.
  for(int point=0;point<p.grid*p.grid;point+=p.batch) {
    p.sam.bind("point_coords",p.points.as<float>()+point*2);
    p.sam.bind("mask_logits",p.masks.as<float>()+size_t(point)*3*p.mask_width*p.mask_height);
    p.sam.bind("quality",p.quality.as<float>()+point*3);
    p.sam.bind("object_presence",p.presence.as<float>()+point);
    p.sam.enqueue(s); // Outputs go directly into the bounded candidate bank.
  }
  prepareMasks(p.masks.as<float>(),p.quality.as<float>(),p.presence.as<float>(),p.candidates,p.mask_width*p.mask_height,
    p.qt,p.st,p.min_area,p.max_fraction,p.bits.as<uint32_t>(),p.areas.as<int>(),p.scores.as<float>(),p.candidate_confidence.as<float>(),s);
  selectMasks(p.bits.as<uint32_t>(),p.areas.as<int>(),p.scores.as<float>(),p.candidate_confidence.as<float>(),p.candidates,
    (p.mask_width*p.mask_height+31)/32,p.max_regions,p.nms,p.selected.as<int>(),p.selected_count.as<int>(),slot->confidence,s);
  paintRegions(p.masks.as<float>(),p.selected.as<int>(),slot->confidence,p.mask_width,p.mask_height,p.width,p.height,p.max_regions,slot->regions,s);
  // Four-byte scheduling boundary. Masks/features remain on device.
  check(cudaMemcpyAsync(&slot->count,p.selected_count.data,sizeof(int),cudaMemcpyDeviceToHost,s),"read selected region count");
  check(cudaStreamSynchronize(s),"wait for proposal count");
  if(slot->count) {
    regionBounds(slot->regions,p.width,p.height,p.max_regions,p.bounds.as<int>(),s);
    for(int r=0;r<slot->count;r+=p.batch) {
      regionCrops(device_rgb,slot->regions,p.width,p.height,slot->count,p.batch,r,p.bounds.as<int>(),p.encoder_size,static_cast<float *>(p.encoder.get("crops")),s);
      p.encoder.bind("embeddings",slot->embeddings+size_t(r)*p.dimension);p.encoder.enqueue(s);
    }
    normalizeFeatures(slot->embeddings,slot->count,p.dimension,s);
  }
  check(cudaEventRecord(slot->ready,s),"record automatic feature frame");
  check(cudaEventSynchronize(slot->ready),"complete automatic inference");
  return std::make_unique<Frame>(Frame{std::move(rgb),std::move(slot),std::move(depth)});
}
} // namespace sfm_perception

void rclcpp::TypeAdapter<sfm_perception::Frame,sfm_perception::msg::SemanticFrame>::convert_to_ros_message(
    const custom_type &source,ros_message_type &destination) {
  auto host=sfm_perception::download(source);
  destination.header=source.rgb->header;destination.width=source.gpu->width;destination.height=source.gpu->height;
  destination.embedding_model=source.gpu->embedding_model;destination.region_count=source.gpu->count;destination.embedding_dim=source.gpu->dimension;
  const auto *regions=host.regions.ptr<uint16_t>();destination.regions.assign(regions,regions+host.regions.total());
  destination.embeddings=std::move(host.embeddings);destination.confidence=std::move(host.confidence);
}
void rclcpp::TypeAdapter<sfm_perception::Frame,sfm_perception::msg::SemanticFrame>::convert_to_custom(const ros_message_type &,custom_type &) {
  throw std::runtime_error("Live GPU frames require intra-process composition; SemanticFrame is for recording");
}
