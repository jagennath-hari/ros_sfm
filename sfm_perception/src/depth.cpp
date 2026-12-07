#include "sfm_perception/depth.hpp"
#include "tensorrt.hpp"
#include <rclcpp/time.hpp>
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <array>

namespace sfm_perception {
DepthStorage::DepthStorage(int w,int h):width(w),height(h) {
  try {
    check(cudaMalloc(reinterpret_cast<void**>(&bgr),size_t(w)*h*3),"allocate shared depth RGB");
    check(cudaMalloc(reinterpret_cast<void**>(&depth),size_t(w)*h*sizeof(float)),"allocate metric depth");
    check(cudaMalloc(reinterpret_cast<void**>(&weight),size_t(w)*h*sizeof(float)),"allocate depth weights");
    check(cudaMalloc(reinterpret_cast<void**>(&source),size_t(w)*h),"allocate depth provenance");
    check(cudaMalloc(reinterpret_cast<void**>(&prediction),size_t(w)*h*sizeof(float)),"allocate raw predicted depth");
    check(cudaEventCreateWithFlags(&ready,cudaEventDisableTiming),"create depth fence");
  } catch(...) {cudaFree(bgr);cudaFree(depth);cudaFree(weight);cudaFree(source);cudaFree(prediction);throw;}
}
DepthStorage::~DepthStorage() {
  if(ready){cudaEventSynchronize(ready);cudaEventDestroy(ready);}
  cudaFree(bgr);cudaFree(depth);cudaFree(weight);cudaFree(source);cudaFree(prediction);
}
HostDepth downloadDepth(const DepthFrame&frame) {
  const auto&s=*frame.gpu;check(cudaEventSynchronize(s.ready),"wait for metric depth");
  HostDepth out{cv::Mat(s.height,s.width,CV_32FC1),cv::Mat(s.height,s.width,CV_32FC1),cv::Mat(s.height,s.width,CV_8UC1),cv::Mat(s.height,s.width,CV_32FC1)};
  size_t pixels=size_t(s.width)*s.height;
  check(cudaMemcpy(out.depth.data,s.depth,pixels*4,cudaMemcpyDeviceToHost),"download final depth for PCL");
  check(cudaMemcpy(out.weight.data,s.weight,pixels*4,cudaMemcpyDeviceToHost),"download final depth reliability");
  check(cudaMemcpy(out.source.data,s.source,pixels,cudaMemcpyDeviceToHost),"download final depth provenance");
  check(cudaMemcpy(out.prediction.data,s.prediction,pixels*4,cudaMemcpyDeviceToHost),"download unfitted prediction for LiDAR consistency checks");
  return out;
}
struct DepthPipeline::Impl {
  YAML::Node manifest;
  detail::Engine engine;
  detail::Stream stream;
  detail::Buffer sparse,raw_sparse;
  int width,height;
  float min_depth,max_depth,predicted_weight;
  double max_gap;
  std::vector<std::string> states;
  std::vector<std::shared_ptr<DepthStorage>> pool;
  int64_t last_stamp{};bool started{false};std::string camera_frame;std::array<double,12> calibration{};
  explicit Impl(const std::string&bundle):manifest(YAML::LoadFile((std::filesystem::path(bundle)/"manifest.yaml").string())),
      engine(std::filesystem::path(bundle)/"depth.engine") {
    if(manifest["schema_version"].as<int>()!=1 || manifest["precision"].as<std::string>()!="fp16" || manifest["stream_mode"].as<std::string>()!="unbuffered")
      throw std::runtime_error("Expected verified causal Depth Pro 2 FP16 bundle");
    width=manifest["width"].as<int>();height=manifest["height"].as<int>();
    min_depth=manifest["min_depth"].as<float>();max_depth=manifest["max_depth"].as<float>();
    predicted_weight=manifest["predicted_weight"].as<float>();max_gap=manifest["max_time_gap"].as<double>();
    if(width<64 || height<64 || !(min_depth>0 && max_depth>min_depth && predicted_weight>0 && predicted_weight<=1 && max_gap>0))
      throw std::runtime_error("Invalid depth bundle dimensions/settings");
    engine.shape("frame",{1,3,height,width});engine.shape("inverse_depth",{1,height,width});
    states=manifest["state_names"].as<std::vector<std::string>>();
    for(const auto&name:states) {
      auto shape=manifest["state_shapes"][name].as<std::vector<int64_t>>();
      for(const auto&tensor:{name,"next_"+name}) {
        auto dims=engine.engine->getTensorShape(tensor.c_str());
        if(dims.nbDims!=int(shape.size()) || engine.engine->getTensorDataType(tensor.c_str())!=nvinfer1::DataType::kFLOAT)
          throw std::runtime_error("Depth state contract mismatch");
        for(int j=0;j<dims.nbDims;++j)if(dims.d[j]!=shape[j])throw std::runtime_error("Depth state shape mismatch");
      }
    }
    sparse.allocate(size_t(width)*height*4);raw_sparse.allocate(size_t(width)*height*2);
    for(int i=0;i<3;++i)pool.push_back(std::make_shared<DepthStorage>(width,height));
  }
  void reset() {
    for(const auto&name:states)for(const auto&tensor:{name,"next_"+name}) {
      auto dims=engine.engine->getTensorShape(tensor.c_str());size_t bytes=4;
      for(int j=0;j<dims.nbDims;++j)bytes*=dims.d[j];
      check(cudaMemsetAsync(engine.get(tensor),0,bytes,stream.value),"reset causal depth state");
    }
  }
  ~Impl(){cudaStreamSynchronize(stream.value);}
};
DepthPipeline::DepthPipeline(const std::string&bundle):impl_(std::make_unique<Impl>(bundle)){}
DepthPipeline::~DepthPipeline()=default;
std::unique_ptr<DepthFrame> DepthPipeline::infer(sensor_msgs::msg::Image::ConstSharedPtr rgb,
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info,sensor_msgs::msg::Image::ConstSharedPtr sparse) {
  auto&p=*impl_;const size_t pixels=size_t(p.width)*p.height;
  if(!info || rgb->encoding!="bgr8" || int(rgb->width)!=p.width || int(rgb->height)!=p.height ||
     rgb->step<rgb->width*3 || rgb->data.size()<size_t(rgb->step)*rgb->height ||
     info->width!=rgb->width || info->height!=rgb->height || info->header.frame_id!=rgb->header.frame_id ||
     !std::isfinite(info->p[0]) || info->p[0]<=0)
    throw std::runtime_error("Depth Pro 2 requires rectified bgr8 and calibrated CameraInfo at the exported resolution");
  if(sparse && (sparse->width!=rgb->width || sparse->height!=rgb->height || sparse->header.frame_id!=rgb->header.frame_id ||
      (sparse->encoding!="32FC1" && sparse->encoding!="16UC1") || sparse->is_bigendian ||
      sparse->step<sparse->width*(sparse->encoding=="32FC1"?4:2) || sparse->data.size()<size_t(sparse->step)*sparse->height))
    throw std::runtime_error("Sparse reference depth must be registered little-endian 32FC1 metres or 16UC1 millimetres");
  std::shared_ptr<DepthStorage> slot;
  for(auto&candidate:p.pool)if(candidate.use_count()==1){slot=candidate;break;}
  if(!slot)return {};
  const auto s=p.stream.value;auto stamp=rclcpp::Time(rgb->header.stamp).nanoseconds();
  if(!p.started || stamp<=p.last_stamp || (stamp-p.last_stamp)*1e-9>p.max_gap ||
      p.camera_frame!=rgb->header.frame_id || p.calibration!=info->p)p.reset();
  p.started=true;p.last_stamp=stamp;p.camera_frame=rgb->header.frame_id;p.calibration=info->p;
  check(cudaMemcpy2DAsync(slot->bgr,p.width*3,rgb->data.data(),rgb->step,p.width*3,p.height,cudaMemcpyHostToDevice,s),"upload shared RGB once");
  if(!sparse)check(cudaMemsetAsync(p.sparse.data,0,pixels*4,s),"clear unavailable sparse depth");
  else if(sparse->encoding=="32FC1")check(cudaMemcpy2DAsync(p.sparse.data,p.width*4,sparse->data.data(),sparse->step,p.width*4,p.height,cudaMemcpyHostToDevice,s),"upload sparse metric reference");
  else {
    check(cudaMemcpy2DAsync(p.raw_sparse.data,p.width*2,sparse->data.data(),sparse->step,p.width*2,p.height,cudaMemcpyHostToDevice,s),"upload millimetre reference");
    sparseMillimetres(p.raw_sparse.as<uint16_t>(),p.sparse.as<float>(),int(pixels),s);
  }
  prepareDepthRgb(slot->bgr,p.width,p.height,static_cast<float*>(p.engine.get("frame")),s);
  p.engine.enqueue(s);
  finishMetricDepth(static_cast<float*>(p.engine.get("inverse_depth")),p.sparse.as<float>(),p.width,p.height,
    info->p[0],p.min_depth,p.max_depth,p.predicted_weight,slot->depth,slot->weight,slot->source,slot->prediction,s);
  for(const auto&name:p.states) {
    std::swap(p.engine.buffers.at(name),p.engine.buffers.at("next_"+name));
    p.engine.bind(name.c_str(),p.engine.get(name));p.engine.bind(("next_"+name).c_str(),p.engine.get("next_"+name));
  }
  check(cudaEventRecord(slot->ready,s),"record depth frame fence");
  // Retain pageable RGB/reference source memory until both asynchronous uploads
  // and inference complete; downstream components retain this shared slot.
  check(cudaEventSynchronize(slot->ready),"complete causal depth inference");
  return std::make_unique<DepthFrame>(DepthFrame{std::move(rgb),std::move(info),std::move(slot)});
}
}
void rclcpp::TypeAdapter<sfm_perception::DepthFrame,sensor_msgs::msg::Image>::convert_to_ros_message(
    const custom_type&source,ros_message_type&destination) {
  const auto&s=*source.gpu;sfm_perception::check(cudaEventSynchronize(s.ready),"wait for depth serialization");
  destination.header=source.rgb->header;destination.width=s.width;destination.height=s.height;
  destination.encoding="32FC1";destination.is_bigendian=false;destination.step=s.width*4;destination.data.resize(size_t(s.width)*s.height*4);
  sfm_perception::check(cudaMemcpy(destination.data.data(),s.depth,destination.data.size(),cudaMemcpyDeviceToHost),"serialize diagnostic depth");
}
void rclcpp::TypeAdapter<sfm_perception::DepthFrame,sensor_msgs::msg::Image>::convert_to_custom(const ros_message_type&,custom_type&) {
  throw std::runtime_error("Live depth GPU frames require intra-process composition");
}
