#pragma once
#include "sfm_perception/geometry.hpp"
#include <cuda_runtime.h>

namespace sfm_perception::geometry_cuda {
constexpr int tile_size=32;
struct History {
  const float *depth{},*weight{};
  double previous_from_current[12]{};
};
struct Parameters {
  GeometryConfig camera;
  History history[3];
  int history_count{};
};
#ifdef __CUDACC__
__device__ inline bool valid(float z,double maximum) {return isfinite(z) && z>0 && z<=maximum;}
__device__ inline float tolerance(const GeometryConfig&c,double z) {return c.absolute_tolerance+c.relative_tolerance*z;}
__device__ inline double3 ray(const GeometryConfig&c,int x,int y,float z) {
  return make_double3((x-c.cx)*z/c.fx,(y-c.cy)*z/c.fy,z);
}
__device__ inline double3 transform(const double *m,double3 p) {
  return make_double3(m[0]*p.x+m[1]*p.y+m[2]*p.z+m[3],
    m[4]*p.x+m[5]*p.y+m[6]*p.z+m[7],m[8]*p.x+m[9]*p.y+m[10]*p.z+m[11]);
}
#endif
void anchors(const Parameters&,const float*,const float*,const uint8_t*,float*,cudaStream_t);
void filter(const Parameters&,const float*,const float*,const uint8_t*,const uint16_t*,const float*,
  float*,uint16_t*,float3*,unsigned long long*,cudaStream_t);
void project(const GeometryConfig&,const uint8_t*,const float*,const float*,const uint8_t*,
  const uint16_t*,const uint8_t*,const float3*,GeometryPoint*,uint8_t*,cudaStream_t);
void overlay(const GeometryConfig&,const uint8_t*,const uint16_t*,const uint8_t*,uint8_t*,cudaStream_t);
void select(void*,size_t&,const GeometryPoint*,const uint8_t*,GeometryPoint*,int*,int,cudaStream_t);
}
