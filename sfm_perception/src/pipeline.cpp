#include "sfm_perception/frame.hpp"
#include "sfm_perception/kernels.hpp"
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
namespace {
struct Buffer {
  void *data{};
  ~Buffer() { if(data) cudaFree(data); }
  void allocate(size_t bytes) {
    if(data) throw std::logic_error("GPU buffer already allocated");
    check(cudaMalloc(&data,bytes),"allocate device buffer");
  }
  template<class T> T *as() const { return static_cast<T *>(data); }
};
struct Stream {
  cudaStream_t value{};
  Stream() { check(cudaStreamCreateWithFlags(&value,cudaStreamNonBlocking),"create inference stream"); }
  ~Stream() { if(value) { cudaStreamSynchronize(value); cudaStreamDestroy(value); } }
};
struct Logger final : nvinfer1::ILogger {
  void log(Severity severity,const char *message) noexcept override {
    if(severity<=Severity::kWARNING) std::cerr<<"[TensorRT] "<<message<<'\n';
  }
};
std::vector<char> read(const std::filesystem::path &path) {
  std::ifstream f(path,std::ios::binary|std::ios::ate);
  if(!f || f.tellg()<=0) throw std::runtime_error("Missing/empty model asset: "+path.string());
  std::vector<char> bytes(static_cast<size_t>(f.tellg())); f.seekg(0);
  if(!f.read(bytes.data(),bytes.size())) throw std::runtime_error("Cannot read model asset: "+path.string());
  return bytes;
}
struct Engine {
  Logger logger;
  std::unique_ptr<nvinfer1::IRuntime> runtime;
  std::unique_ptr<nvinfer1::ICudaEngine> engine;
  std::unique_ptr<nvinfer1::IExecutionContext> context;
  std::map<std::string,std::unique_ptr<Buffer>> buffers;
  explicit Engine(const std::filesystem::path &path, const std::vector<std::string> &external = {}) {
    auto bytes=read(path);
    runtime.reset(nvinfer1::createInferRuntime(logger));
    if(!runtime) throw std::runtime_error("TensorRT runtime creation failed");
    engine.reset(runtime->deserializeCudaEngine(bytes.data(),bytes.size()));
    if(!engine) throw std::runtime_error("Engine incompatible/corrupt; remove this engine cache and prepare again: "+path.string());
    context.reset(engine->createExecutionContext());
    if(!context) throw std::runtime_error("Cannot create TensorRT execution context");
    for(int i=0;i<engine->getNbIOTensors();++i) {
      const char *name=engine->getIOTensorName(i);
      if(engine->getTensorLocation(name)!=nvinfer1::TensorLocation::kDEVICE)
        throw std::runtime_error("Expected device tensor: "+std::string(name));
      auto type=engine->getTensorDataType(name);
      size_t element=type==nvinfer1::DataType::kFLOAT ? 4 : type==nvinfer1::DataType::kINT64 ? 8 : 0;
      if(!element) throw std::runtime_error("Engine contract requires FP32 I/O or int64 tokens: "+std::string(name));
      auto dims=engine->getTensorShape(name); size_t size=element;
      for(int j=0;j<dims.nbDims;++j) {
        if(dims.d[j]<=0 || size>std::numeric_limits<size_t>::max()/dims.d[j])
          throw std::runtime_error("Expected bounded static TensorRT tensor: "+std::string(name));
        size*=dims.d[j];
      }
      if(std::find(external.begin(),external.end(),name)!=external.end()) continue;
      auto buffer=std::make_unique<Buffer>(); buffer->allocate(size);
      if(!context->setTensorAddress(name,buffer->data)) throw std::runtime_error("TensorRT binding failed");
      buffers.emplace(name,std::move(buffer));
    }
  }
  void *get(const std::string &name) const { return buffers.at(name)->data; }
  void shape(const char *name,std::initializer_list<int64_t> expected) const {
    auto dims=engine->getTensorShape(name);
    if(dims.nbDims!=int(expected.size())) throw std::runtime_error(std::string("Wrong tensor rank: ")+name);
    int index=0;
    for(auto value:expected) if(dims.d[index++]!=value) throw std::runtime_error(std::string("Wrong tensor shape: ")+name);
  }
  void bind(const char *name,void *pointer) {
    if(!context->setTensorAddress(name,pointer)) throw std::runtime_error(std::string("Cannot bind ")+name);
  }
  void enqueue(cudaStream_t stream) {
    if(!context->enqueueV3(stream)) throw std::runtime_error("TensorRT enqueueV3 failed");
  }
};
}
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
HostFrame download(const Frame &frame) {
  const auto &s=*frame.gpu;
  check(cudaEventSynchronize(s.ready),"wait for feature frame");
  HostFrame result{cv::Mat(s.height,s.width,CV_16UC1),
                   std::vector<float>(size_t(s.count)*s.dimension),std::vector<float>(s.count)};
  check(cudaMemcpy(result.regions.data,s.regions,size_t(s.width)*s.height*sizeof(uint16_t),cudaMemcpyDeviceToHost),"download final region indices for CPU mapper");
  if(s.count) {
    check(cudaMemcpy(result.embeddings.data(),s.embeddings,result.embeddings.size()*sizeof(float),cudaMemcpyDeviceToHost),"download final region features");
    check(cudaMemcpy(result.confidence.data(),s.confidence,s.count*sizeof(float),cudaMemcpyDeviceToHost),"download final region confidence");
  }
  return result;
}
struct Pipeline::Impl {
  std::filesystem::path root;
  YAML::Node manifest;
  Engine vision,sam,clip;
  Stream stream;
  Buffer image,bounds,points,labels,masks,quality,presence,bits,areas,scores,candidate_confidence,selected,selected_count;
  std::vector<std::shared_ptr<Storage>> pool;
  int width{},height{},size{},mask_width{},mask_height{},batch{},grid{},max_regions{},candidates{},dimension{512};
  float qt{},st{},nms{},max_fraction{};int min_area{};
  explicit Impl(const std::string &bundle):root(bundle),manifest(YAML::LoadFile((root/"manifest.yaml").string())),
    vision(root/"sam3_vision.engine"),
    sam(root/"sam3_decoder.engine",{"fpn_0","fpn_1","fpn_2","point_coords","point_labels","mask_logits","quality","object_presence"}),
    clip(root/"clip.engine",{"embeddings"}) {
    if(manifest["schema_version"].as<int>()!=3 || manifest["precision"].as<std::string>()!="fp16")
      throw std::runtime_error("Expected automatic SAM3 FP16 bundle schema 3; run prepare-models");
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
    clip.shape("crops",{batch,3,224,224});clip.shape("embeddings",{batch,dimension});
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
std::unique_ptr<Frame> Pipeline::infer(sensor_msgs::msg::Image::ConstSharedPtr rgb) {
  auto &p=*impl_;
  if(rgb->encoding!="bgr8" || !rgb->width || !rgb->height || rgb->width>8192 || rgb->height>8192 ||
     rgb->step<rgb->width*3 || rgb->data.size()<size_t(rgb->step)*rgb->height)
    throw std::runtime_error("Expected valid bgr8 image");
  if(p.pool.empty()) {
    p.width=int(rgb->width);p.height=int(rgb->height);p.image.allocate(size_t(p.width)*p.height*3);
    for(int i=0;i<3;++i)p.pool.push_back(std::make_shared<Storage>(p.width,p.height,p.max_regions,p.dimension));
  }
  if(int(rgb->width)!=p.width || int(rgb->height)!=p.height)throw std::runtime_error("Image dimensions changed");
  std::shared_ptr<Storage> slot;
  for(auto &candidate:p.pool)if(candidate.use_count()==1){slot=candidate;break;}
  if(!slot)return {};
  const auto s=p.stream.value;
  check(cudaMemcpy2DAsync(p.image.data,size_t(p.width)*3,rgb->data.data(),rgb->step,size_t(p.width)*3,p.height,cudaMemcpyHostToDevice,s),"upload RGB boundary");
  check(cudaMemsetAsync(slot->confidence,0,p.max_regions*sizeof(float),s),"clear region confidence");
  check(cudaMemsetAsync(p.selected.data,255,p.max_regions*sizeof(int),s),"clear selected masks");
  check(cudaMemsetAsync(p.selected_count.data,0,sizeof(int),s),"clear selected count");
  resizeNormalize(p.image.as<uint8_t>(),p.width,p.height,static_cast<float *>(p.vision.get("pixel_values")),p.size,p.size,s);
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
      clipCrops(p.image.as<uint8_t>(),slot->regions,p.width,p.height,slot->count,p.batch,r,p.bounds.as<int>(),static_cast<float *>(p.clip.get("crops")),s);
      p.clip.bind("embeddings",slot->embeddings+size_t(r)*p.dimension);p.clip.enqueue(s);
    }
    normalizeFeatures(slot->embeddings,slot->count,p.dimension,s);
  }
  check(cudaEventRecord(slot->ready,s),"record automatic feature frame");
  check(cudaEventSynchronize(slot->ready),"complete automatic inference");
  return std::make_unique<Frame>(Frame{std::move(rgb),std::move(slot)});
}
} // namespace sfm_perception

void rclcpp::TypeAdapter<sfm_perception::Frame,sfm_perception::msg::SemanticFrame>::convert_to_ros_message(
    const custom_type &source,ros_message_type &destination) {
  auto host=sfm_perception::download(source);
  destination.header=source.rgb->header;destination.width=source.gpu->width;destination.height=source.gpu->height;
  destination.region_count=source.gpu->count;destination.embedding_dim=source.gpu->dimension;
  const auto *regions=host.regions.ptr<uint16_t>();destination.regions.assign(regions,regions+host.regions.total());
  destination.embeddings=std::move(host.embeddings);destination.confidence=std::move(host.confidence);
}
void rclcpp::TypeAdapter<sfm_perception::Frame,sfm_perception::msg::SemanticFrame>::convert_to_custom(const ros_message_type &,custom_type &) {
  throw std::runtime_error("Live GPU frames require intra-process composition; SemanticFrame is for recording");
}
