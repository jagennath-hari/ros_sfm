#include "geometry.cuh"
#include <math_constants.h>
#include <cub/block/block_radix_sort.cuh>
#include <cub/block/block_reduce.cuh>

namespace sfm_perception::geometry_cuda {
namespace {
// One block owns a 32x32 anchor tile. Sort exact residuals cooperatively;
// invalid lanes sort last. No per-frame host vectors or approximate median.
__global__ void anchorKernel(Parameters p,const float*depth,const float*prediction,
    const uint8_t*source,float*errors) {
  using Sort=cub::BlockRadixSort<float,256,4>;
  using Reduce=cub::BlockReduce<int,256>;
  __shared__ union {typename Sort::TempStorage sort;typename Reduce::TempStorage reduce;} scratch;
  __shared__ int count;
  float values[4];int accepted=0;
  for(int item=0;item<4;++item) {
    int local=threadIdx.x*4+item,x=blockIdx.x*tile_size+local%tile_size,y=blockIdx.y*tile_size+local/tile_size;
    float error=CUDART_INF_F;
    if(x<p.camera.width && y<p.camera.height) {
      int index=y*p.camera.width+x;float z=depth[index];
      if(prediction && (source[index]&1) && valid(z,p.camera.maximum)) {
        float predicted=prediction[index];error=valid(predicted,p.camera.maximum)?fabsf(predicted-z)/tolerance(p.camera,z):3.f;
        ++accepted;
      }
    }
    values[item]=error;
  }
  int sum=Reduce(scratch.reduce).Sum(accepted);
  if(threadIdx.x==0)count=sum;
  __syncthreads(); // Shared union may now be reused by the sorter.
  Sort(scratch.sort).Sort(values);
  __syncthreads();
  int tile=blockIdx.y*gridDim.x+blockIdx.x;
  if(count<3) {if(threadIdx.x==0)errors[tile]=0;}
  else for(int item=0;item<4;++item)if(int(threadIdx.x)*4+item==count/2)errors[tile]=values[item];
}

// 32x8 output pixels share a one-pixel depth halo. Every lane participates in
// the load/barrier, including lanes outside a partially filled edge block.
__global__ void filterKernel(Parameters p,const float*depth,const float*weight,
    const uint8_t*source,const uint16_t*regions,const float*anchors,
    float*filtered,uint16_t*eroded,float3*normals,unsigned long long*stats) {
  __shared__ float neighbourhood[10][34];
  int lane=threadIdx.y*32+threadIdx.x;
  for(int i=lane;i<340;i+=256) {
    int u=blockIdx.x*32+i%34-1,v=blockIdx.y*8+i/34-1;
    neighbourhood[i/34][i%34]=(u>=0 && v>=0 && u<p.camera.width && v<p.camera.height)?depth[v*p.camera.width+u]:0;
  }
  __syncthreads();
  int x=blockIdx.x*32+threadIdx.x,y=blockIdx.y*8+threadIdx.y;
  if(x>=p.camera.width || y>=p.camera.height)return;
  int index=y*p.camera.width+x;float z=neighbourhood[threadIdx.y+1][threadIdx.x+1],w=weight[index];
  uint16_t region=regions?regions[index]:0;
  normals[index]=make_float3(0,0,0);eroded[index]=region;filtered[index]=0;
  if(!valid(z,p.camera.maximum) || !isfinite(w) || w<=0)return;
  float neighbours[4]={neighbourhood[threadIdx.y+1][threadIdx.x],neighbourhood[threadIdx.y+1][threadIdx.x+2],
    neighbourhood[threadIdx.y][threadIdx.x+1],neighbourhood[threadIdx.y+2][threadIdx.x+1]};
  bool edge=x<1 || y<1 || x+1>=p.camera.width || y+1>=p.camera.height;
  for(int i=0;i<4;++i)edge|=!valid(neighbours[i],p.camera.maximum) || fabsf(neighbours[i]-z)>tolerance(p.camera,z);
  float3 normal=make_float3(0,0,0);
  if(!edge) {
    auto a=ray(p.camera,x+1,y,neighbours[1]),b=ray(p.camera,x-1,y,neighbours[0]);
    auto c=ray(p.camera,x,y+1,neighbours[3]),d=ray(p.camera,x,y-1,neighbours[2]);
    double3 h=make_double3(a.x-b.x,a.y-b.y,a.z-b.z),v=make_double3(c.x-d.x,c.y-d.y,c.z-d.z);
    double3 n=make_double3(h.y*v.z-h.z*v.y,h.z*v.x-h.x*v.z,h.x*v.y-h.y*v.x);
    double length=sqrt(n.x*n.x+n.y*n.y+n.z*n.z);
    if(length>1e-8)normal=make_float3(n.x/length,n.y/length,n.z/length);
  }
  normals[index]=normal;
  if(regions && (x<2 || y<2 || x+2>=p.camera.width || y+2>=p.camera.height ||
    regions[index-2]!=region || regions[index+2]!=region || regions[index-2*p.camera.width]!=region || regions[index+2*p.camera.width]!=region))eroded[index]=0;
  if(source[index]&1) {filtered[index]=w;return;}
  if(edge){atomicAdd(stats,1ULL);return;}
  int columns=(p.camera.width+tile_size-1)/tile_size;
  float error=anchors[(y/tile_size)*columns+x/tile_size];
  if(error>2){atomicAdd(stats+2,1ULL);return;}
  auto point=ray(p.camera,x,y,z);float consistency=1;
  for(int i=0;i<p.history_count;++i) {
    const auto&old=p.history[i];auto q=transform(old.previous_from_current,point);
    if(q.z<=0)continue;
    double px=p.camera.fx*q.x/q.z+p.camera.cx,py=p.camera.fy*q.y/q.z+p.camera.cy;
    // Check before integer conversion (also handles nonfinite/outsize poses).
    if(!isfinite(px) || !isfinite(py) || px<=-.5 || py<=-.5 || px>=p.camera.width-.5 || py>=p.camera.height-.5)continue;
    int u=int(round(px)),v=int(round(py)),previous=v*p.camera.width+u;
    if(old.weight[previous]<=0)continue;
    float observed=old.depth[previous];if(!valid(observed,p.camera.maximum))continue;
    float residual=q.z-observed,tol=tolerance(p.camera,observed);
    if(residual>tol)continue;
    if(residual < -tol){atomicAdd(stats+1,1ULL);return;}
    double ratio=residual/tol;
    consistency=fminf(consistency,float(1./(1.+ratio*ratio)));
  }
  double length=sqrt(point.x*point.x+point.y*point.y+point.z*point.z);
  float angle=(normal.x!=0 || normal.y!=0 || normal.z!=0)?fmax(.15,fabs((normal.x*point.x+normal.y*point.y+normal.z*point.z)/length)):.5;
  float result=w*(consistency*angle/(1+(z/15.)*(z/15.))/(1+error*error));
  filtered[index]=result<.025f?0:result;
}
}
void anchors(const Parameters&p,const float*d,const float*prediction,const uint8_t*s,float*out,cudaStream_t stream) {
  anchorKernel<<<dim3((p.camera.width+31)/32,(p.camera.height+31)/32),256,0,stream>>>(p,d,prediction,s,out);
}
void filter(const Parameters&p,const float*d,const float*w,const uint8_t*s,const uint16_t*r,const float*a,
    float*out,uint16_t*eroded,float3*n,unsigned long long*stats,cudaStream_t stream) {
  filterKernel<<<dim3((p.camera.width+31)/32,(p.camera.height+7)/8),dim3(32,8),0,stream>>>(p,d,w,s,r,a,out,eroded,n,stats);
}
}
