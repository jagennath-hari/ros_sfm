#include "sfm_perception/kernels.hpp"
#include <cfloat>
#include <cmath>

namespace sfm_perception {
void check(cudaError_t status, const char *operation);
namespace {
// Bilinear interpolation with half-pixel coordinates and edge clamping. RGB
// channels are selected directly from BGR; no intermediate color image exists.
__device__ float sample(const uint8_t *bgr, int w, int h, float x, float y, int c,
                        const uint16_t *mask = nullptr, int region = 0) {
  x = fminf(fmaxf(x, 0.f), w - 1.f); y = fminf(fmaxf(y, 0.f), h - 1.f);
  int x0 = int(x), y0 = int(y), x1 = min(x0 + 1, w - 1), y1 = min(y0 + 1, h - 1);
  float ax = x - x0, ay = y - y0, value = 0.f;
  const int xs[2] = {x0, x1}, ys[2] = {y0, y1};
  for (int j = 0; j < 2; ++j) for (int i = 0; i < 2; ++i) {
    int p = ys[j] * w + xs[i];
    if (!mask || mask[p] == region)
      value += float(bgr[3*p + (2-c)]) * (i ? ax : 1-ax) * (j ? ay : 1-ay);
  }
  return value / 255.f;
}
__global__ void resizeKernel(const uint8_t *src, int w, int h, float *dst, int ow, int oh) {
  int x = blockIdx.x * blockDim.x + threadIdx.x, y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= ow || y >= oh) return;
  for (int c = 0; c < 3; ++c)
    dst[c*ow*oh + y*ow + x] = (sample(src, w, h, (x+.5f)*w/ow-.5f,
      (y+.5f)*h/oh-.5f, c) - .5f) / .5f;
}
__global__ void initBounds(int *bounds, int n, int w, int h) {
  int r = blockIdx.x*blockDim.x+threadIdx.x;
  if (r < n) { bounds[4*r]=w; bounds[4*r+1]=h; bounds[4*r+2]=-1; bounds[4*r+3]=-1; }
}
__global__ void boundsKernel(const uint16_t *regions, int w, int h, int *bounds) {
  int x=blockIdx.x*blockDim.x+threadIdx.x, y=blockIdx.y*blockDim.y+threadIdx.y;
  if (x>=w || y>=h) return;
  int r=int(regions[y*w+x])-1;
  if (r>=0) { atomicMin(bounds+4*r,x); atomicMin(bounds+4*r+1,y);
    atomicMax(bounds+4*r+2,x); atomicMax(bounds+4*r+3,y); }
}
__global__ void cropKernel(const uint8_t *src, const uint16_t *regions, int w, int h,
                           const int *bounds, int count, int offset, float *dst) {
  int x=blockIdx.x*blockDim.x+threadIdx.x, y=blockIdx.y*blockDim.y+threadIdx.y;
  int batch=blockIdx.z, r=batch+offset;
  if (x>=224 || y>=224) return;
  int x0=bounds[4*r], y0=bounds[4*r+1], bw=bounds[4*r+2]-x0+1, bh=bounds[4*r+3]-y0+1;
  int side=max(bw,bh), ox=(side-bw)/2, oy=(side-bh)/2;
  float sx=(x+.5f)*side/224-.5f-ox, sy=(y+.5f)*side/224-.5f-oy;
  const float mean[3]={.48145466f,.4578275f,.40821073f};
  const float stddev[3]={.26862954f,.26130258f,.27577711f};
  for (int c=0;c<3;++c) {
    float value=0;
    if (r<count && bw>0 && bh>0 && sx>=0 && sx<bw && sy>=0 && sy<bh)
      value=sample(src,w,h,x0+sx,y0+sy,c,regions,r+1);
    dst[(batch*3+c)*224*224+y*224+x]=(value-mean[c])/stddev[c];
  }
}
// One block per region. All 256 threads participate in every barrier, including
// when D is not a multiple of blockDim.x. Shared reductions avoid a CPU norm or
// a host round trip before cosine similarity. This kernel deliberately keeps
// reductions in FP32 even when the TensorRT network uses FP16 internally.
__global__ void normalizeKernel(float *features, int dim) {
  __shared__ float sums[256];
  int r=blockIdx.x, lane=threadIdx.x;
  float sum=0;
  for(int d=lane; d<dim; d+=256) { float v=features[r*dim+d]; sum+=v*v; }
  sums[lane]=sum; __syncthreads();
  for(int step=128;step;step/=2) { if(lane<step) sums[lane]+=sums[lane+step]; __syncthreads(); }
  float scale=isfinite(sums[0]) && sums[0]>1e-12f ? rsqrtf(sums[0]) : 0;
  for(int d=lane;d<dim;d+=256) features[r*dim+d]=scale ? features[r*dim+d]*scale : 0;
}
__global__ void qualityKernel(const float *masks,const float *quality,const float *presence,
    int pixels,int words,float qt,float st,int min_area,float max_fraction,
    uint32_t *bits,int *areas,float *scores,float *confidence) {
  int c=blockIdx.x,t=threadIdx.x;
  __shared__ int counts[3][256];
  int area=0,high=0,low=0;
  for(int word=t;word<words;word+=256) {
    uint32_t packed=0;
    for(int bit=0;bit<32;++bit) {
      int p=word*32+bit;
      if(p<pixels) { float v=masks[c*pixels+p];
        if(isfinite(v)) { if(v>0) {packed|=uint32_t(1)<<bit;++area;} high+=v>1;low+=v> -1; }
      }
    }
    bits[c*words+word]=packed;
  }
  counts[0][t]=area;counts[1][t]=high;counts[2][t]=low;__syncthreads();
  for(int step=128;step;step/=2) {
    if(t<step) for(int k=0;k<3;++k) counts[k][t]+=counts[k][t+step];
    __syncthreads();
  }
  if(t==0) {
    float stable=counts[2][0] ? float(counts[1][0])/counts[2][0] : 0;
    float q=quality[c], object=presence[c/3];
    bool valid=isfinite(q) && isfinite(object) && q>=qt && object>=.5f && stable>=st &&
      counts[0][0]>=min_area && counts[0][0]<=pixels*max_fraction;
    float score=valid ? fminf(q,1.f)*stable : -FLT_MAX;
    areas[c]=counts[0][0];scores[c]=score;confidence[c]=valid ? score : 0;
  }
}
__global__ void chooseKernel(float *scores,const float *confidence,int n,int step,
                             int *selected,int *count,float *weights) {
  __shared__ float best[256];__shared__ int ids[256];
  int t=threadIdx.x, id=-1;float value=-FLT_MAX;
  for(int c=t;c<n;c+=256) if(scores[c]>value) {value=scores[c];id=c;}
  best[t]=value;ids[t]=id;__syncthreads();
  for(int stride=128;stride;stride/=2) {
    if(t<stride && (best[t+stride]>best[t] ||
       (best[t+stride]==best[t] && ids[t+stride]>=0 && (ids[t]<0 || ids[t+stride]<ids[t])))) {
      best[t]=best[t+stride];ids[t]=ids[t+stride];
    }
    __syncthreads();
  }
  if(t==0) {
    int winner=best[0]>0 ? ids[0] : -1;selected[step]=winner;
    if(winner>=0) {scores[winner]=-FLT_MAX;*count=step+1;weights[step]=confidence[winner];}
  }
}
__global__ void suppressKernel(const uint32_t *bits,const int *areas,float *scores,int words,
                               const int *selected,int step,float threshold) {
  int c=blockIdx.x,t=threadIdx.x,winner=selected[step];
  if(winner<0 || scores[c]<=0) return; // Uniform within each block, before barriers.
  __shared__ int sums[256];int overlap=0;
  for(int w=t;w<words;w+=256) overlap+=__popc(bits[c*words+w]&bits[winner*words+w]);
  sums[t]=overlap;__syncthreads();
  for(int stride=128;stride;stride/=2) {if(t<stride)sums[t]+=sums[t+stride];__syncthreads();}
  if(t==0) {int union_area=areas[c]+areas[winner]-sums[0];
    if(union_area>0 && float(sums[0])/union_area>threshold) scores[c]=-FLT_MAX;}
}
__global__ void paintKernel(const float *masks,const int *selected,const float *weights,
                            int mw,int mh,int w,int h,int max_regions,uint16_t *regions) {
  int x=blockIdx.x*blockDim.x+threadIdx.x,y=blockIdx.y*blockDim.y+threadIdx.y;
  if(x>=w || y>=h)return;
  float fx=fminf(fmaxf((x+.5f)*mw/w-.5f,0.f),mw-1.f),fy=fminf(fmaxf((y+.5f)*mh/h-.5f,0.f),mh-1.f);
  int x0=int(fx),y0=int(fy),x1=min(x0+1,mw-1),y1=min(y0+1,mh-1);
  float ax=fx-x0,ay=fy-y0,best=0;uint16_t region=0;
  for(int r=0;r<max_regions;++r) {
    int c=selected[r];if(c<0)break;const float *mask=masks+c*mw*mh;
    float v=(1-ay)*((1-ax)*mask[y0*mw+x0]+ax*mask[y0*mw+x1])+ay*((1-ax)*mask[y1*mw+x0]+ax*mask[y1*mw+x1]);
    float score=weights[r]/(1+expf(-v));
    if(v>0 && score>best) {best=score;region=r+1;}
  }
  regions[y*w+x]=region;
}

}
void resizeNormalize(const uint8_t *src,int w,int h,float *dst,int ow,int oh,cudaStream_t s) {
  resizeKernel<<<dim3((ow+15)/16,(oh+15)/16),dim3(16,16),0,s>>>(src,w,h,dst,ow,oh);
  check(cudaGetLastError(),"SAM preprocessing kernel");
}
void prepareMasks(const float *m,const float *q,const float *p,int n,int pixels,float qt,float st,
    int min_area,float max_fraction,uint32_t *bits,int *areas,float *scores,float *confidence,cudaStream_t s) {
  qualityKernel<<<n,256,0,s>>>(m,q,p,pixels,(pixels+31)/32,qt,st,min_area,max_fraction,bits,areas,scores,confidence);
  check(cudaGetLastError(),"automatic mask quality/stability kernel");
}
void selectMasks(const uint32_t *bits,const int *areas,float *scores,const float *confidence,
    int n,int words,int max_regions,float threshold,int *selected,int *count,float *weights,cudaStream_t s) {
  for(int r=0;r<max_regions;++r) {
    chooseKernel<<<1,256,0,s>>>(scores,confidence,n,r,selected,count,weights);
    suppressKernel<<<n,256,0,s>>>(bits,areas,scores,words,selected,r,threshold);
  }
  check(cudaGetLastError(),"automatic mask selection/NMS kernels");
}
void paintRegions(const float *m,const int *selected,const float *weights,int mw,int mh,int w,int h,
                  int n,uint16_t *regions,cudaStream_t s) {
  paintKernel<<<dim3((w+15)/16,(h+15)/16),dim3(16,16),0,s>>>(m,selected,weights,mw,mh,w,h,n,regions);
  check(cudaGetLastError(),"automatic region image kernel");
}
void regionBounds(const uint16_t *regions,int w,int h,int n,int *bounds,cudaStream_t s) {
  initBounds<<<(n+127)/128,128,0,s>>>(bounds,n,w,h);
  boundsKernel<<<dim3((w+15)/16,(h+15)/16),dim3(16,16),0,s>>>(regions,w,h,bounds);
  check(cudaGetLastError(),"region bounds kernel");
}
void clipCrops(const uint8_t *src,const uint16_t *regions,int w,int h,int count,int batch,int offset,
               const int *bounds,float *dst,cudaStream_t s) {
  cropKernel<<<dim3(14,14,batch),dim3(16,16),0,s>>>(src,regions,w,h,bounds,count,offset,dst);
  check(cudaGetLastError(),"masked CLIP crop kernel");
}
void normalizeFeatures(float *features,int count,int dimension,cudaStream_t s) {
  if(count) normalizeKernel<<<count,256,0,s>>>(features,dimension);
  check(cudaGetLastError(),"CLIP feature normalization kernel");
}
}  // namespace sfm_perception
