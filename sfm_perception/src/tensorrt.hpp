#pragma once
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <vector>
namespace sfm_perception {void check(cudaError_t,const char *);}
namespace sfm_perception::detail {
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
inline Logger &sharedLogger() {static Logger logger;return logger;}
inline std::vector<char> read(const std::filesystem::path &path) {
  std::ifstream f(path,std::ios::binary|std::ios::ate);
  if(!f || f.tellg()<=0) throw std::runtime_error("Missing/empty model asset: "+path.string());
  std::vector<char> bytes(static_cast<size_t>(f.tellg())); f.seekg(0);
  if(!f.read(bytes.data(),bytes.size())) throw std::runtime_error("Cannot read model asset: "+path.string());
  return bytes;
}
struct Engine {
  Logger &logger;
  std::unique_ptr<nvinfer1::IRuntime> runtime;
  std::unique_ptr<nvinfer1::ICudaEngine> engine;
  std::unique_ptr<nvinfer1::IExecutionContext> context;
  std::map<std::string,std::unique_ptr<Buffer>> buffers;
  explicit Engine(const std::filesystem::path &path, const std::vector<std::string> &external = {}):logger(sharedLogger()) {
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
