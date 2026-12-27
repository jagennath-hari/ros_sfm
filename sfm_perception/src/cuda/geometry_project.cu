#include "geometry.cuh"
#include <stdexcept>
#include <cub/device/device_select.cuh>

namespace sfm_perception::geometry_cuda {
namespace {
__global__ void overlayKernel(int pixels,const uint8_t*bgr,const uint16_t*regions,const uint8_t*labels,uint8_t*out) {
  int index=blockIdx.x*blockDim.x+threadIdx.x;if(index>=pixels)return;
  uint16_t label=regions?regions[index]:labels[index];
  const int multiplier[3]={67,131,43};
  for(int c=0;c<3;++c)out[3*index+c]=label?__float2uint_rn(.5f*(bgr[3*index+c]+(label*multiplier[c])%192+63)):bgr[3*index+c];
}
__global__ void projectKernel(GeometryConfig c,const uint8_t*bgr,const float*depth,const float*weight,
    const uint8_t*source,const uint16_t*regions,const uint8_t*labels,const float3*normals,
    GeometryPoint*points,uint8_t*flags) {
  int columns=(c.width+c.stride-1)/c.stride,rows=(c.height+c.stride-1)/c.stride;
  for(int i=blockIdx.x*blockDim.x+threadIdx.x;i<columns*rows;i+=gridDim.x*blockDim.x) {
    int x=(i%columns)*c.stride,y=(i/columns)*c.stride,index=y*c.width+x;
    float z=depth[index],w=weight[index];
    bool accepted=valid(z,c.maximum) && z>=c.minimum && isfinite(w) && w>0;
    flags[i]=accepted;GeometryPoint out{};
    if(accepted) {
      auto p=transform(c.world_from_camera.data(),ray(c,x,y,z));auto n=normals[index];
      const double*m=c.world_from_camera.data();
      out={float(p.x),float(p.y),float(p.z),float(m[0]*n.x+m[1]*n.y+m[2]*n.z),
        float(m[4]*n.x+m[5]*n.y+m[6]*n.z),float(m[8]*n.x+m[9]*n.y+m[10]*n.z),fminf(w,1.f),
        uint32_t(bgr[index*3])|(uint32_t(bgr[index*3+1])<<8)|(uint32_t(bgr[index*3+2])<<16),
        source[index],regions[index],labels?uint32_t(labels[index]):0};
    }
    points[i]=out;
  }
}
}
void project(const GeometryConfig&c,const uint8_t*b,const float*d,const float*w,const uint8_t*s,
    const uint16_t*r,const uint8_t*l,const float3*n,GeometryPoint*p,uint8_t*f,cudaStream_t stream) {
  int count=((c.width+c.stride-1)/c.stride)*((c.height+c.stride-1)/c.stride);
  projectKernel<<<(count+255)/256,256,0,stream>>>(c,b,d,w,s,r,l,n,p,f);
}
void overlay(const GeometryConfig&c,const uint8_t*b,const uint16_t*r,const uint8_t*l,uint8_t*out,cudaStream_t stream) {
  int pixels=c.width*c.height;overlayKernel<<<(pixels+255)/256,256,0,stream>>>(pixels,b,r,l,out);
}
void select(void*scratch,size_t&bytes,const GeometryPoint*input,const uint8_t*flags,
    GeometryPoint*output,int*count,int size,cudaStream_t stream) {
  auto status=cub::DeviceSelect::Flagged(scratch,bytes,input,flags,output,count,size,stream);
  if(status!=cudaSuccess)throw std::runtime_error(cudaGetErrorString(status));
}
}
