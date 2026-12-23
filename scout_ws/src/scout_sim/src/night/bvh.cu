// Static triangle acceleration for isolated Scout simulation / prediction.
// Host and device share the exact CPU sort and triangle subtraction.
// Build with --fmad=false. No fast-math, depth offsets or approximate shadows.
#include <cuda_runtime.h>
#include <math_constants.h>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <new>
#include <exception>
#include <stdexcept>
#include <algorithm>
#include "../spatial/raycast.cpp"
namespace accel {
struct Face { double3 v,e1,e2; int id; };
struct Tree { double3 lo,hi; int first,stop,left,right; };
static double3 cv(const Vec& p){return make_double3(p[0],p[1],p[2]);}
__device__ __forceinline__ double3 sub(double3 a,double3 b){
 return make_double3(a.x-b.x,a.y-b.y,a.z-b.z);
}
__device__ __forceinline__ double3 prod(double3 a,double3 b){
 return make_double3(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x);
}
__device__ __forceinline__ double inner(double3 a,double3 b){
 return a.x*b.x+a.y*b.y+a.z*b.z;
}
__device__ __forceinline__ void plane(double low,double high,double o,double inv,double& a,double& b){
 if(!isfinite(inv)){if(o<low || o>high)a=1.e100;return;}
 double x=(low-o)*inv, y=(high-o)*inv;
 a=fmax(a,fmin(x,y));b=fmin(b,fmax(x,y));
}
__device__ __forceinline__ double entry(const Tree& node,double3 o,double3 inv,double a,double b){
 plane(node.lo.x,node.hi.x,o.x,inv.x,a,b);plane(node.lo.y,node.hi.y,o.y,inv.y,a,b);plane(node.lo.z,node.hi.z,o.z,inv.z,a,b);
 return (a<=b)?a:1.e100;
}
__global__ void cast_d(const Tree* __restrict__ tree,const Face* __restrict__ tri,
   int n,const double3* __restrict__ os,const double3* __restrict__ ds,int step,double near0,double far0,
   double* out,int* ids,int* error) {
 int i=int(blockIdx.x)*int(blockDim.x)+int(threadIdx.x);
 if(i>=n)return;
 double3 o=os[i*step],d=ds[i],inv=make_double3(1./d.x,1./d.y,1./d.z);
 double best=far0;int hit=-1;
 int stack[34];int depth=0,id=0;
 for(;;){
   const Tree& s=tree[id];
   if(s.left!=-1){
     int l=s.left,r=s.right;
     double a=entry(tree[l],o,inv,near0,best),b=entry(tree[r],o,inv,near0,best);
     if(a<=best||b<=best){
       id=a<b?l:r;
       if(a<=best&&b<=best){
         if(depth==34){atomicExch(error,1);return;}
         stack[depth++]=a<b?r:l;
       }
       continue;
     }
   }else{
     for(int k=s.first;k<s.stop;k++){
       const Face& f=tri[k];double3 p=prod(d,f.e2);
       double det=inner(f.e1,p);
       if(fabs(det)<1.e-13)continue;
       double3 x=sub(o,f.v);double u=inner(x,p)/det;
       if(u< -1.e-9||u>1.+1.e-9)continue;
       double3 q=prod(x,f.e1);double v=inner(d,q)/det;
       if(v< -1.e-9||u+v>1.+1.e-9)continue;
       double t=inner(f.e2,q)/det;
       if(t>=near0&&(t<best||(t==best&&(hit<0||f.id<hit)))){best=t;hit=f.id;}
     }
   }
   if(!depth)break;
   id=stack[--depth];
 }
 ids[i]=hit;out[i]=(hit<0)?CUDART_INF:best;
}
void check(cudaError_t c){if(c!=cudaSuccess)throw std::runtime_error(cudaGetErrorString(c));}
template<class T>void allocate(T*& p,size_t n,const T* src=nullptr){
 check(cudaMalloc((void**)&p,n*sizeof(T)));
 if(src)check(cudaMemcpy(p,src,n*sizeof(T),cudaMemcpyHostToDevice));
}
struct Raycast {
 Tree* nodes=nullptr; Face* tris=nullptr;double3 *o=nullptr,*d=nullptr;
 double* t=nullptr;int *ids=nullptr,*error=nullptr;int limit=0;
 ~Raycast(){for(void* q:{(void*)nodes,(void*)tris,(void*)o,(void*)d,(void*)t,(void*)ids,(void*)error})if(q)cudaFree(q);}
 void init(const Mesh& m,int cap){
   size_t bytes=sizeof(Tree)*m.nodes.size()+sizeof(Face)*m.tris.size()+cap*(2*sizeof(double3)+sizeof(double)+sizeof(int));
   size_t free,total;check(cudaMemGetInfo(&free,&total));
   if(free<bytes+(256ull<<20))throw std::runtime_error("insufficient GPU memory");
   std::vector<Tree> host;host.reserve(m.nodes.size());
   for(auto& a:m.nodes)host.push_back({cv(a.box.lo),cv(a.box.hi),a.start,a.stop,a.left,a.right});
   allocate(nodes,host.size(),host.data());
   std::vector<Face> f;f.reserve(m.tris.size());for(auto& a:m.tris)f.push_back({cv(a.v),cv(a.e1),cv(a.e2),a.id});
   allocate(tris,f.size(),f.data());allocate(o,cap);allocate(d,cap);allocate(t,cap);allocate(ids,cap);allocate(error,1);limit=cap;
 }
 void cast(const double* orig,int per,const double* dir,int n,double near0,double far0,double* dist,int* index){
   if(per!=0&&per!=3)throw std::invalid_argument("origin stride");
   if(n<0||n>limit)throw std::invalid_argument("batch size");
   if(!n)return;
   check(cudaMemcpy(o,orig,sizeof(double3)*(per?n:1),cudaMemcpyHostToDevice));
   check(cudaMemcpy(d,dir,sizeof(double3)*n,cudaMemcpyHostToDevice));
   check(cudaMemset(error,0,sizeof(int)));
   cast_d<<<(n+127)/128,128>>>(nodes,tris,n,o,d,int(per!=0),near0,far0,t,ids,error);
   check(cudaGetLastError());
   check(cudaMemcpy(dist,t,n*sizeof(double),cudaMemcpyDeviceToHost));
   check(cudaMemcpy(index,ids,n*sizeof(int),cudaMemcpyDeviceToHost));
   int fail=0;check(cudaMemcpy(&fail,error,sizeof(int),cudaMemcpyDeviceToHost));
   if(fail)throw std::runtime_error("BVH stack overflow");
 }
};
static thread_local char msg[256]="";
void report(const std::exception& e){std::snprintf(msg,sizeof(msg),"%s",e.what());}
}
extern "C" {
const char* scout_gpu_error(){return accel::msg;}
void* scout_gpu_open(const double* xyz,int n,int cap){
 if(!xyz || n<=0 || cap<=0||cap>1048576)return nullptr;
 accel::Raycast* a=nullptr;
 try{
   static_assert(sizeof(double3)==sizeof(double)*3);
   a=new accel::Raycast; Mesh m(xyz,n);a->init(m,cap);return a;
 }catch(const std::exception& e){delete a;accel::report(e);return nullptr;}
}
void scout_gpu_close(void* a){delete static_cast<accel::Raycast*>(a);}
int scout_gpu_cast(void* a,const double* orig,int stride,const double* dir,int n,double near0,double far0,double* dist,int* index){
 if(!a||!orig||!dir||!dist||!index || !(near0>=0&&far0>near0))return 1;
 try{static_cast<accel::Raycast*>(a)->cast(orig,stride,dir,n,near0,far0,dist,index);return 0;}
 catch(const std::exception& e){accel::report(e);return 2;}
}
}
