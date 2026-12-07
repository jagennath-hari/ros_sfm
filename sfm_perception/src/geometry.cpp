#include "sfm_perception/geometry.hpp"
#include "cuda/geometry.cuh"
#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <vector>

namespace sfm_perception {
void check(cudaError_t,const char*);
namespace {
struct DeviceBuffer {
  void *data{};size_t capacity{};
  ~DeviceBuffer(){if(data)cudaFree(data);}
  DeviceBuffer()=default;
  DeviceBuffer(const DeviceBuffer&)=delete;
  DeviceBuffer&operator=(const DeviceBuffer&)=delete;
  void reserve(size_t size) {
    if(size<=capacity)return;
    if(data){check(cudaFree(data),"resize geometry buffer");data=nullptr;capacity=0;}
    check(cudaMalloc(&data,size),"allocate geometry buffer");capacity=size;
  }
  template<class T>T*as()const{return static_cast<T*>(data);}
};
struct PinnedOutput {
  void *data{};size_t bytes{};
  cv::Mat weight,regions,raw_depth,raw_weight,raw_source,raw_prediction,raw_regions,overlay;
  GeometryPoint *points{};int *count{};unsigned long long *stats{};
  PinnedOutput(int w,int h,size_t maximum) {
    size_t pixels=size_t(w)*h,offset=0;
    auto reserve=[&](size_t size,size_t alignment){offset=(offset+alignment-1)&~(alignment-1);size_t begin=offset;offset+=size;return begin;};
    auto weight_offset=reserve(pixels*4,4),region_offset=reserve(pixels*2,2);
    auto depth_offset=reserve(pixels*4,4),raw_weight_offset=reserve(pixels*4,4),source_offset=reserve(pixels,1);
    auto prediction_offset=reserve(pixels*4,4),raw_regions_offset=reserve(pixels*2,2),overlay_offset=reserve(pixels*3,1);
    auto point_offset=reserve(maximum*sizeof(GeometryPoint),16),stats_offset=reserve(32,8);bytes=offset;
    check(cudaMallocHost(&data,bytes),"allocate pinned geometry output");
    auto b=static_cast<uint8_t*>(data);
    weight=cv::Mat(h,w,CV_32FC1,b+weight_offset);regions=cv::Mat(h,w,CV_16UC1,b+region_offset);
    raw_depth=cv::Mat(h,w,CV_32FC1,b+depth_offset);raw_weight=cv::Mat(h,w,CV_32FC1,b+raw_weight_offset);
    raw_source=cv::Mat(h,w,CV_8UC1,b+source_offset);raw_prediction=cv::Mat(h,w,CV_32FC1,b+prediction_offset);
    raw_regions=cv::Mat(h,w,CV_16UC1,b+raw_regions_offset);overlay=cv::Mat(h,w,CV_8UC3,b+overlay_offset);
    points=reinterpret_cast<GeometryPoint*>(b+point_offset);
    stats=reinterpret_cast<unsigned long long*>(b+stats_offset);count=reinterpret_cast<int*>(stats+3);
  }
  PinnedOutput(const PinnedOutput&)=delete;
  PinnedOutput&operator=(const PinnedOutput&)=delete;
  ~PinnedOutput(){if(data)cudaFreeHost(data);}
};
std::array<double,12> relative(const std::array<double,12>&old,const std::array<double,12>&current) {
  std::array<double,12> out{};
  for(int r=0;r<3;++r) {
    for(int c=0;c<3;++c)for(int k=0;k<3;++k)out[r*4+c]+=old[k*4+r]*current[k*4+c];
    for(int k=0;k<3;++k)out[r*4+3]+=old[k*4+r]*(current[k*4+3]-old[k*4+3]);
  }
  return out;
}
void validate(const GeometryConfig&c,const cv::Mat&bgr,const cv::Mat&d,const cv::Mat&w,const cv::Mat&s,
    const cv::Mat&p,const cv::Mat&r,const cv::Mat&labels,bool live) {
  if(c.width<1 || c.height<1 || c.width>8192 || c.height>8192 || c.stride<1 || c.stride>8192 ||
      !std::isfinite(c.fx) || c.fx<=0 || !std::isfinite(c.fy) || c.fy<=0 ||
      !std::isfinite(c.cx) || !std::isfinite(c.cy) || !std::isfinite(c.minimum) || !std::isfinite(c.maximum) ||
      c.minimum<0 || c.maximum<=c.minimum || !std::isfinite(c.stamp) || !std::isfinite(c.baseline) || c.baseline<0 ||
      !std::isfinite(c.absolute_tolerance) || c.absolute_tolerance<=0 || !std::isfinite(c.relative_tolerance) || c.relative_tolerance<0 ||
      !std::all_of(c.world_from_camera.begin(),c.world_from_camera.end(),[](double x){return std::isfinite(x);}))
    throw std::invalid_argument("Invalid CUDA geometry calibration/pose/settings");
  auto image=[&](const cv::Mat&v,int type,bool optional=false) {
    if(optional && v.empty())return;
    if(v.cols!=c.width || v.rows!=c.height || v.type()!=type)throw std::invalid_argument("CUDA geometry input shape/type mismatch");
  };
  image(bgr,CV_8UC3);image(d,CV_32FC1,live);image(w,CV_32FC1,live);image(s,CV_8UC1,live);
  image(p,CV_32FC1,true);image(r,CV_16UC1,true);image(labels,CV_8UC1);
}
}
struct GeometryPipeline::Impl {
  struct History {DeviceBuffer depth,weight;GeometryConfig camera;};
  cudaStream_t stream{};
  int width{},height{},stride{},device{};bool started{};
  std::array<double,12> last_pose{};
  GeometryStats totals;
  DeviceBuffer raw_depth,raw_weight,raw_source,prediction,raw_regions,bgr,labels;
  DeviceBuffer filtered,eroded,normals,anchors,points,flags,compact,count,stats,scratch,overlay;
  std::deque<std::unique_ptr<History>> history;
  std::unique_ptr<History> spare_history;
  std::vector<std::shared_ptr<PinnedOutput>> outputs;
  Impl() {
    check(cudaGetDevice(&device),"get geometry CUDA device");
    check(cudaStreamCreateWithFlags(&stream,cudaStreamNonBlocking),"create geometry stream");
  }
  ~Impl(){cudaSetDevice(device);if(stream){cudaStreamSynchronize(stream);cudaStreamDestroy(stream);}}
  void upload(DeviceBuffer&target,const cv::Mat&image) {
    size_t row=image.cols*image.elemSize();target.reserve(row*image.rows);
    check(cudaMemcpy2DAsync(target.data,row,image.data,image.step,row,image.rows,cudaMemcpyHostToDevice,stream),"upload cached geometry input");
  }
  void configure(const GeometryConfig&c) {
    if(width==c.width && height==c.height && stride==c.stride)return;
    check(cudaStreamSynchronize(stream),"resize geometry workspace");
    history.clear();spare_history.reset();outputs.clear();started=false;
    width=c.width;height=c.height;stride=c.stride;
    size_t pixels=size_t(width)*height,maximum=size_t((width+stride-1)/stride)*((height+stride-1)/stride);
    filtered.reserve(pixels*4);eroded.reserve(pixels*2);normals.reserve(pixels*sizeof(float3));
    anchors.reserve(size_t((width+31)/32)*((height+31)/32)*4);
    points.reserve(maximum*sizeof(GeometryPoint));flags.reserve(maximum);compact.reserve(maximum*sizeof(GeometryPoint));
    count.reserve(sizeof(int));stats.reserve(3*sizeof(unsigned long long));
    size_t bytes=0;geometry_cuda::select(nullptr,bytes,points.as<GeometryPoint>(),flags.as<uint8_t>(),compact.as<GeometryPoint>(),count.as<int>(),maximum,stream);
    scratch.reserve(bytes);
  }
  GeometryResult process(const GeometryConfig&c,const cv::Mat&rgb,const cv::Mat&depth,const cv::Mat&weight,
      const cv::Mat&source,const cv::Mat&pred,const cv::Mat&regions,const cv::Mat&legacy,const DeviceGeometryInput&gpu) {
    // Replay state may be constructed in a worker and adopted on the ROS thread.
    check(cudaSetDevice(device),"select geometry CUDA device");
    const bool live=gpu.depth!=nullptr;
    validate(c,rgb,depth,weight,source,pred,regions,legacy,live);configure(c);
    if(live && (!gpu.weight || !gpu.source || !gpu.bgr || !gpu.depth_ready))throw std::invalid_argument("Incomplete shared CUDA depth input");
    if(gpu.regions && !gpu.regions_ready)throw std::invalid_argument("CUDA regions require a producer fence");
    int maximum=((width+stride-1)/stride)*((height+stride-1)/stride);
    std::shared_ptr<PinnedOutput> host;
    for(auto&candidate:outputs)if(candidate.use_count()==1){host=candidate;break;}
    if(!host) {
      if(outputs.size()>=2)throw std::runtime_error("Pinned geometry output pool busy; release prepared observations");
      host=std::make_shared<PinnedOutput>(width,height,maximum);outputs.push_back(host);
    }
    if(!history.empty()) {
      const auto&old=history.back()->camera;
      if(old.fx!=c.fx || old.fy!=c.fy || old.cx!=c.cx || old.cy!=c.cy || c.stamp-old.stamp>2 || c.stamp<old.stamp) {
        history.clear();started=false;
      }
    }
    geometry_cuda::Parameters parameters;parameters.camera=c;parameters.history_count=history.size();
    for(size_t i=0;i<history.size();++i) {
      parameters.history[i].depth=history[i]->depth.as<float>();parameters.history[i].weight=history[i]->weight.as<float>();
      auto matrix=relative(history[i]->camera.world_from_camera,c.world_from_camera);
      std::copy(matrix.begin(),matrix.end(),parameters.history[i].previous_from_current);
    }
    double distance=0;for(int i:{3,7,11})distance+=std::pow(c.world_from_camera[i]-last_pose[i],2);
    bool independent=!started || std::sqrt(distance)>=c.baseline;
    const float *d,*w,*p=nullptr;const uint8_t *s,*b;
    if(live) {
      check(cudaStreamWaitEvent(stream,gpu.depth_ready,0),"wait for shared depth geometry");
      d=gpu.depth;w=gpu.weight;s=gpu.source;b=gpu.bgr;p=gpu.prediction;
    }else {
      upload(raw_depth,depth);upload(raw_weight,weight);upload(raw_source,source);upload(bgr,rgb);
      d=raw_depth.as<float>();w=raw_weight.as<float>();s=raw_source.as<uint8_t>();b=bgr.as<uint8_t>();
      if(!pred.empty()){upload(prediction,pred);p=prediction.as<float>();}
    }
    const uint16_t *r=nullptr;
    if(gpu.regions) {check(cudaStreamWaitEvent(stream,gpu.regions_ready,0),"wait for shared region geometry");r=gpu.regions;}
    else if(!regions.empty()){upload(raw_regions,regions);r=raw_regions.as<uint16_t>();}
    upload(labels,legacy);
    check(cudaMemsetAsync(stats.data,0,3*sizeof(unsigned long long),stream),"clear geometry counters");
    geometry_cuda::anchors(parameters,d,p,s,anchors.as<float>(),stream);
    geometry_cuda::filter(parameters,d,w,s,r,anchors.as<float>(),filtered.as<float>(),eroded.as<uint16_t>(),normals.as<float3>(),stats.as<unsigned long long>(),stream);
    geometry_cuda::project(c,b,d,filtered.as<float>(),s,eroded.as<uint16_t>(),labels.as<uint8_t>(),normals.as<float3>(),points.as<GeometryPoint>(),flags.as<uint8_t>(),stream);
    if(c.generate_overlay) {
      overlay.reserve(size_t(width)*height*3);
      geometry_cuda::overlay(c,b,r,labels.as<uint8_t>(),overlay.as<uint8_t>(),stream);
    }
    check(cudaGetLastError(),"launch depth consistency/normal/projection kernels");
    size_t scratch_bytes=scratch.capacity;
    geometry_cuda::select(scratch.data,scratch_bytes,points.as<GeometryPoint>(),flags.as<uint8_t>(),compact.as<GeometryPoint>(),count.as<int>(),maximum,stream);
    if(independent || history.empty()) {
      auto saved=std::move(spare_history);if(!saved)saved=std::make_unique<History>();
      size_t bytes=size_t(width)*height*4;saved->depth.reserve(bytes);saved->weight.reserve(bytes);saved->camera=c;
      check(cudaMemcpyAsync(saved->depth.data,d,bytes,cudaMemcpyDeviceToDevice,stream),"retain depth history on device");
      check(cudaMemcpyAsync(saved->weight.data,filtered.data,bytes,cudaMemcpyDeviceToDevice,stream),"retain filtered history on device");
      history.push_back(std::move(saved));if(history.size()>3){spare_history=std::move(history.front());history.pop_front();}
      last_pose=c.world_from_camera;started=true;
    }
    auto copy=[&](void*to,const void*from,size_t bytes){check(cudaMemcpyAsync(to,from,bytes,cudaMemcpyDeviceToHost,stream),"download geometry CPU boundary");};
    copy(host->count,count.data,sizeof(int));copy(host->stats,stats.data,3*sizeof(unsigned long long));
    copy(host->weight.data,filtered.data,size_t(width)*height*4);
    if(r)copy(host->regions.data,eroded.data,size_t(width)*height*2);
    GeometryResult result;
    result.raw_depth=depth;result.raw_weight=weight;result.raw_source=source;result.raw_prediction=pred;result.raw_regions=regions;
    if(live && depth.empty()){copy(host->raw_depth.data,d,size_t(width)*height*4);result.raw_depth=host->raw_depth;}
    if(live && weight.empty()){copy(host->raw_weight.data,w,size_t(width)*height*4);result.raw_weight=host->raw_weight;}
    if(live && source.empty()){copy(host->raw_source.data,s,size_t(width)*height);result.raw_source=host->raw_source;}
    if(live && pred.empty() && p){copy(host->raw_prediction.data,p,size_t(width)*height*4);result.raw_prediction=host->raw_prediction;}
    if(gpu.regions && regions.empty()){copy(host->raw_regions.data,r,size_t(width)*height*2);result.raw_regions=host->raw_regions;}
    if(c.generate_overlay){copy(host->overlay.data,overlay.data,size_t(width)*height*3);result.overlay=host->overlay;}
    check(cudaStreamSynchronize(stream),"complete geometry filtering");
    if(*host->count<0 || *host->count>maximum)throw std::runtime_error("Invalid CUDA geometry selection count");
    copy(host->points,compact.data,size_t(*host->count)*sizeof(GeometryPoint));
    check(cudaStreamSynchronize(stream),"complete compact cloud download");
    totals.boundary+=host->stats[0];totals.temporal+=host->stats[1];totals.anchor+=host->stats[2];
    result.weight=host->weight;result.regions=r?host->regions:cv::Mat{};result.points=host->points;
    result.count=*host->count;result.independent=independent;result.owner=host;return result;
  }
};
GeometryPipeline::GeometryPipeline():impl_(std::make_unique<Impl>()){}
GeometryPipeline::~GeometryPipeline()=default;
GeometryResult GeometryPipeline::process(const GeometryConfig&c,const cv::Mat&rgb,const cv::Mat&d,
    const cv::Mat&w,const cv::Mat&s,const cv::Mat&p,const cv::Mat&r,const cv::Mat&l,const DeviceGeometryInput&gpu) {
  try {return impl_->process(c,rgb,d,w,s,p,r,l,gpu);}
  catch(...) {cudaStreamSynchronize(impl_->stream);throw;}
}
GeometryStats GeometryPipeline::stats()const{return impl_->totals;}
}
