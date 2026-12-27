#pragma once
#include <cuda_runtime_api.h>
#include <opencv2/core.hpp>
#include <array>
#include <cstdint>
#include <memory>

namespace sfm_perception {
// Compact CPU/PCL boundary. Device selection preserves raster order, including
// region/normal correspondence, rather than assigning indices with atomics.
struct GeometryPoint {
  float x,y,z,nx,ny,nz,weight;
  uint32_t rgb,source,region,label;
};
struct GeometryConfig {
  int width{},height{},stride{4};
  bool generate_overlay{};
  double fx{},fy{},cx{},cy{},minimum{.1},maximum{30.},stamp{};
  double absolute_tolerance{.08},relative_tolerance{.03},baseline{.10};
  std::array<double,12> world_from_camera{}; // Row-major rigid 3x4 transform.
};
struct DeviceGeometryInput {
  const float *depth{},*weight{},*prediction{};
  const uint8_t *source{},*bgr{};
  const uint16_t *regions{};
  cudaEvent_t depth_ready{},regions_ready{};
};
struct GeometryStats {uint64_t boundary{},temporal{},anchor{};};
struct GeometryResult {
  cv::Mat weight,regions;
  cv::Mat raw_depth,raw_weight,raw_source,raw_prediction,raw_regions,overlay;
  const GeometryPoint *points{};
  size_t count{};
  bool independent{};
  std::shared_ptr<void> owner; // Keeps pinned download storage alive.
};
class GeometryPipeline {
public:
  GeometryPipeline();
  ~GeometryPipeline();
  GeometryPipeline(const GeometryPipeline&)=delete;
  GeometryPipeline&operator=(const GeometryPipeline&)=delete;
  // CPU inputs support cached replay. Live frames pass existing device buffers
  // and producer events; these inputs never make a CPU-to-GPU round trip.
  GeometryResult process(const GeometryConfig&,const cv::Mat&bgr,const cv::Mat&depth,
    const cv::Mat&weight,const cv::Mat&source,const cv::Mat&prediction,
    const cv::Mat&regions,const cv::Mat&labels,const DeviceGeometryInput&device={});
  GeometryStats stats()const;
private:
  struct Impl;std::unique_ptr<Impl> impl_;
};
}
