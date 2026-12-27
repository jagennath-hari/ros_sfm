#include <cuda_runtime.h>
#include <cstdint>
#include <cmath>
namespace sfm_perception {
void check(cudaError_t,const char*);
namespace {
__global__ void rgbKernel(const uint8_t *bgr,int width,int height,float *rgb) {
  int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
  if(x>=width || y>=height)return;
  int p=y*width+x;
  for(int c=0;c<3;++c)rgb[c*width*height+p]=bgr[3*p+2-c]/255.f;
}
__global__ void millimetreKernel(const uint16_t*input,float*output,int size) {
  int p=blockIdx.x*blockDim.x+threadIdx.x;if(p<size)output[p]=input[p]*.001f;
}
__global__ void metricKernel(const float *inverse,const float *sparse,int width,int height,
    float fx,float min_depth,float max_depth,float predicted_weight,float *depth,float *weight,uint8_t *source,float *prediction) {
  int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
  if(x>=width || y>=height)return;
  int p=y*width+x;float measured=sparse[p], inv=inverse[p];
  float predicted=isfinite(inv) && inv>0 ? fx/(width*inv) : 0;
  bool valid=isfinite(predicted) && predicted>=min_depth && predicted<=max_depth;
  prediction[p]=valid?predicted:0;
  if(isfinite(measured) && measured>=min_depth && measured<=max_depth) {
    depth[p]=measured;weight[p]=1;source[p]=1;return;
  }
  depth[p]=valid?predicted:0;weight[p]=valid?predicted_weight:0;source[p]=valid?2:0;
}
}
void prepareDepthRgb(const uint8_t *bgr,int width,int height,float *output,cudaStream_t stream) {
  rgbKernel<<<dim3((width+15)/16,(height+15)/16),dim3(16,16),0,stream>>>(bgr,width,height,output);
  check(cudaGetLastError(),"Depth Pro 2 BGR/RGB preprocessing");
}
void sparseMillimetres(const uint16_t*input,float*output,int pixels,cudaStream_t stream) {
  millimetreKernel<<<(pixels+255)/256,256,0,stream>>>(input,output,pixels);
  check(cudaGetLastError(),"sparse depth unit conversion");
}
void finishMetricDepth(const float *inverse,const float *sparse,int width,int height,float fx,
    float min_depth,float max_depth,float predicted_weight,float *depth,float *weight,uint8_t *source,float *prediction,cudaStream_t stream) {
  metricKernel<<<dim3((width+15)/16,(height+15)/16),dim3(16,16),0,stream>>>(inverse,sparse,width,height,
    fx,min_depth,max_depth,predicted_weight,depth,weight,source,prediction);
  check(cudaGetLastError(),"metric depth conversion and measured-depth preservation");
}
}
