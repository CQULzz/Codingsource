"""T121/1. Absolute P106 binary32 endpoints and chart-independent ray addresses.
Ordered GPU batch fusion and snapshot-based visibility updates.

The optional single-origin adapter keeps T119's original prepare, point and
ray reductions and metadata kernels. It uses the same local ray addresses as
the pinned recording mapper. Only simulation uses world_axis and bin121.

Point decisions read an immutable prior, never a map modified by another point.
Each cell reduces candidates in original point order with one GPU thread. Rays
then read a separate post-integration snapshot; their events are ordered by
(point index, ray step) and reduced by one thread per cell. No floating atomics
or last-writer-wins upper-bound updates are used. This defines formerly racy
semantics; it is not bitwise equivalent to an arbitrary legacy GPU schedule.
"""
from __future__ import annotations

import math
import numpy as np
import cupy as cp


_SOURCE = r'''
extern "C" {
// Coordinates enter once, before the relative FP32 position can erase a bit.
// Guarded magnitude <= 2^16 m. Exact product needs <= 29 significant bits.
// A107 world107 gives the same integer (RN64 division and addition).
__device__ int world_axis(float w) {
  return __double2int_rd(__dadd_rn(__dmul_rn((double)w,25.),0.5));
}
__device__ int bin121(int a,int b,int cx,int cy,int width) {
  int r=a-cx+width/2,c=b-cy+width/2;
  r=max(0,min(width-1,r));c=max(0,min(width-1,c));return r*width+c;
}
__device__ bool inside(int idx,int width) {
  int r=idx/width,c=idx%width;return r>0&&r<width-1&&c>0&&c<width-1;
}
__device__ bool valid_point(float x,float y,float z,const float* t,const float* q) {
  float dx=x-t[0],dy=y-t[1],dz=z-t[2];
  float distance=dx*dx+dy*dy+dz*dz;
  float ramp=max(sqrtf(x*x+y*y)-q[7],0.f)*q[6]+q[8];
  return isfinite(x)&&isfinite(y)&&isfinite(z)&&distance>=q[4]*q[4]&&dz<=ramp&&dz<=q[5];
}
__global__ void prepare(const float* points,const float* R,const float* t,const float* q,
 const float* world,int cx,int cy,int* xy,
 const float* prior,int n,int width,float* xyz,float* noise,int* cells,int* flags,float* errors) {
 int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;int m=width*width;
 // Retain the address even for a range rejection or an out-of-chart hit.
 int a=world_axis(world[3*i]),b=world_axis(world[3*i+1]);
 xy[2*i]=a;xy[2*i+1]=b;
 t+=3*i;
 float x=points[3*i],y=points[3*i+1],z=points[3*i+2];
 float c=z-t[2];  // local vertical component, not slant range
 xyz[3*i]=x;xyz[3*i+1]=y;xyz[3*i+2]=z;noise[i]=q[1]*c*c;
 cells[i]=m;flags[i]=0;errors[i]=0;
 if(!valid_point(x,y,z,t,q))return;
 flags[i]=1;int idx=bin121(a,b,cx,cy,width);
 if(!inside(idx,width))return;
 flags[i]|=2;cells[i]=idx;
 float h=prior[idx],v=prior[m+idx];
 if(prior[2*m+idx]>.5f&&fabsf(h-z)<v*q[2]&&v<q[9]/2.f&&prior[3*m+idx]>q[10]) {
  flags[i]|=4;errors[i]=z-h;
 }
}
__global__ void ranges(const int* keys,int n,int m,int* starts,int* ends) {
 int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;int c=keys[i];if(c<0||c>=m)return;
 if(i==0||keys[i-1]!=c)starts[c]=i;
 if(i+1==n||keys[i+1]!=c)ends[c]=i+1;
}
__global__ void drift(const float* errors,const int* flags,int n,int enabled,int min_count,
 float position_noise,float orientation_noise,float position_threshold,float orientation_threshold,
 float max_drift,float alpha,double* result) {
 if(blockIdx.x||threadIdx.x)return;double sum=0;int count=0;
 for(int i=0;i<n;++i)if(flags[i]&4){sum+=(double)errors[i];++count;}
 bool eligible=enabled&&count>min_count&&(position_noise>position_threshold||orientation_noise>orientation_threshold);
 double mean=eligible?sum/count:0.;result[0]=mean;result[1]=count;result[2]=eligible;
 result[3]=eligible&&fabs(mean)<max_drift?mean*alpha:0.;
}
__global__ void reduce_points(const float* prior,const float* xyz,const float* noise,int* flags,
 const long long* order,const int* starts,const int* ends,int m,const float* q,
 float* output,float* newmap) {
 int c=blockIdx.x*blockDim.x+threadIdx.x;if(c>=m)return;
 int start=starts[c],end=ends[c],total=start<0?0:end-start,inliers=0,accepted=0,outliers=0;
 double heights=0,variances=0;float h=prior[c],v=prior[m+c];
 if(start>=0)for(int j=start;j<end;++j)if(flags[order[j]]&4)++inliers;
 if(start>=0)for(int j=start;j<end;++j) {
  long long i=order[j];float z=xyz[3*i+2],measurement=noise[i];
#ifdef SCOUT_DIRECT_INITIALIZATION
  // An unobserved cell has no height prior. The stored placeholder moves
  // with the chart and must neither bias nor reject the first observations.
  if(prior[2*m+c]<=.5f) {
   heights+=(double)z;variances+=(double)measurement;++accepted;flags[i]|=8;
   continue;
  }
#endif
  if(fabsf(h-z)>v*q[2]){++outliers;flags[i]|=16;continue;}
  if(q[11]>.5f&&total>q[12]&&z<h-v*q[2]/total){flags[i]|=32;continue;}
  float denominator=v+measurement;
  float nh=denominator>0?(h*measurement+z*v)/denominator:h;
  float nv=denominator>0?v*measurement/denominator:v;
  heights+=(double)nh;variances+=(double)nv;++accepted;flags[i]|=8; // one owner per input id, read back after reduction
 }
 for(int k=0;k<7;++k){output[k*m+c]=prior[k*m+c];newmap[k*m+c]=0;}
 newmap[c]=(float)heights;newmap[m+c]=(float)variances;newmap[2*m+c]=accepted;
 newmap[3*m+c]=inliers;newmap[4*m+c]=total;
 if(accepted>0) {
  output[c]=(float)(heights/accepted);output[m+c]=(float)(variances/accepted);
  output[2*m+c]=1;output[4*m+c]=0;output[5*m+c]=output[c];output[6*m+c]=0;
  if(output[m+c]>q[17]){output[c]=0;output[m+c]=q[13];output[2*m+c]=0;}
 }else {
  output[m+c]=v+outliers*q[3];
  if(prior[2*m+c]<.5f){output[c]=0;output[m+c]=q[13];output[2*m+c]=0;}
 }
}
__global__ void emit_rays(const float* xyz,const int* flags,const float* t,const float* q,
 const float* world,const float* optics,int cx,int cy,
 const float* fixed,const float* normals,const float* newmap,int n,int width,int steps,
 int* cells,float* upper,float* decrement,int* inflation) {
 int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;int m=width*width;
#ifndef SCOUT_SINGLE_ORIGIN
 t+=3*i;
#endif
 long long base=(long long)i*steps;
#ifndef SCOUT_SPARSE_PAYLOAD
 for(int j=0;j<steps;++j){cells[base+j]=m;upper[base+j]=__int_as_float(0x7f800000);decrement[base+j]=0;inflation[base+j]=0;}
#endif
 if(!(flags[i]&1))return;
 float x=xyz[3*i],y=xyz[3*i+1],z=xyz[3*i+2];
 float vx=x-t[0],vy=y-t[1],vz=z-t[2],length=sqrtf(vx*vx+vy*vy+vz*vz);
 if(!isfinite(length)||length<=0)return;
 float rx=vx/length,ry=vy/length,rz=vz/length;
#ifndef SCOUT_SINGLE_ORIGIN
 // World XY for step j depends only on the two retained XYZ columns and j.
 // Leave T120's local eligibility, step cutoff, z, tail, angle and age untouched.
 world+=3*i;optics+=3*i;
 float ax=__fsub_rn(world[0],optics[0]),ay=__fsub_rn(world[1],optics[1]);
 float az=__fsub_rn(world[2],optics[2]);
 float d=__fsqrt_rn(__fadd_rn(__fadd_rn(__fmul_rn(ax,ax),__fmul_rn(ay,ay)),__fmul_rn(az,az)));
 float ux=__fdiv_rn(ax,d),uy=__fdiv_rn(ay,d);
#endif
 length=min(length,q[14]);float ray_step=q[0]/sqrtf(2.f);int previous=-1;
 for(int j=0;j<steps;++j) {
  float s=(j+1)*ray_step;if(s>=length)break;
  float nx=t[0]+rx*s,ny=t[1]+ry*s,nz=t[2]+rz*s;
#ifdef SCOUT_SINGLE_ORIGIN
  // Match the T119 cell_of expression and truncation exactly. The physical
  // origin is common to all points in a recorded scan.
  int r=(int)(nx/q[0]+.5f*width),col=(int)(ny/q[0]+.5f*width);
  int c=max(0,min(width-1,r))*width+max(0,min(width-1,col));
#else
  float wx=__fadd_rn(optics[0],__fmul_rn(ux,s));
  float wy=__fadd_rn(optics[1],__fmul_rn(uy,s));
  int c=bin121(world_axis(wx),world_axis(wy),cx,cy,width);
#endif
  if(c==previous)continue;previous=c;
  if(!inside(c,width))continue;
  float dx=x-nx,dy=y-ny,dz=z-nz;if(dx*dx+dy*dy+dz*dz<.1f)continue;
  long long event=base+j;
  if(fixed[2*m+c]<.5f) {
   if(nz<fixed[5*m+c]||fixed[6*m+c]<.5f){
    cells[event]=c;upper[event]=nz;
#ifdef SCOUT_SPARSE_PAYLOAD
    decrement[event]=0;inflation[event]=0;
#endif
   }
   continue;
  }
  float age=fixed[4*m+c];if(age<.5f)continue;
  if(fixed[c]<=nz+.01f-min(fixed[m+c],1.f)*.05f)continue;
  float dot=rx*normals[c]+ry*normals[m+c]+rz*normals[2*m+c];
  if(fabsf(dot)<q[15])continue;
  if(newmap[3*m+c]>q[12]&&age<1.f)continue;
  cells[event]=c;decrement[event]=q[16]/(length/q[14]);inflation[event]=1;
  if(nz<fixed[5*m+c]||fixed[6*m+c]<.5f)upper[event]=nz;
#ifdef SCOUT_SPARSE_PAYLOAD
  else upper[event]=__int_as_float(0x7f800000);
#endif
 }
}
__global__ void reduce_rays(const float* fixed,const int* starts,const int* ends,
 const long long* order,const float* upper,const float* decrement,const int* inflation,
 int m,const float* q,float* output) {
 int c=blockIdx.x*blockDim.x+threadIdx.x;if(c>=m)return;
 int start=starts[c],end=ends[c];if(start<0)return;
 double clean=0;int count=0;float best=fixed[6*m+c]>.5f?fixed[5*m+c]:__int_as_float(0x7f800000);
 bool bound=false;
 for(int j=start;j<end;++j){long long event=order[j];clean+=(double)decrement[event];count+=inflation[event];
  if(isfinite(upper[event])){best=min(best,upper[event]);bound=true;}}
 if(bound){output[5*m+c]=best;output[6*m+c]=1;}
 if(count>0){output[2*m+c]=(float)((double)fixed[2*m+c]-clean);output[m+c]=fixed[m+c]+count*q[3];
  if(output[2*m+c]<.5f){output[c]=0;output[m+c]=q[13];output[2*m+c]=0;}}
}
__global__ void metadata(const int* cells,const int* flags,int n,int m,float* points) {
 int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
 points[3*i]=cells[i]<m?cells[i]:0;points[3*i+1]=(flags[i]&1)?1:0;points[3*i+2]=(flags[i]&2)?1:0;
}
}
'''


class DeterministicFusion:
    """GPU stable reductions; float32 map storage, ordered float64 sums."""
    def __init__(self, param, *, direct_initialization=False, optimized=False,
                 recorded_kernels=None):
        self.recorded = recorded_kernels is not None
        if self.recorded and (direct_initialization or not optimized):
            raise ValueError("single-origin adapter requires optimized T119 calibration")
        self.optimized = optimized
        self.param = param
        self.pending121 = None
        self.width = int(param.cell_n)
        self._ray_storage = None
        options=('--std=c++11',)
        if optimized:
            options += ('-DSCOUT_SPARSE_PAYLOAD=1',)
        if self.recorded:
            options += ('-DSCOUT_SINGLE_ORIGIN=1',)
        if direct_initialization:
            options += ('-DSCOUT_DIRECT_INITIALIZATION=1',)
        self.module = cp.RawModule(code=_SOURCE, options=options)
        if self.recorded:
            self.kernels = dict(recorded_kernels)
            self.kernels['emit_rays'] = self.module.get_function('emit_rays')
        else:
            self.kernels = {name:self.module.get_function(name) for name in
                            ('prepare','ranges','drift','reduce_points','emit_rays','reduce_rays','metadata')}

    def _launch(self, name, n, args):
        if n:
            self.kernels[name](((int(n)+127)//128,), (128,), args)

    def _buffers(self, slots, m):
        # A continuous replay varies in length by a few hits every scan.
        # Reuse one rounded allocation rather than pinning four new large
        # blocks in the CuPy memory pool at each new high-water mark.
        if not self.optimized:
            return tuple(cp.empty(slots, dtype) for dtype in
                         (cp.int32, cp.float32, cp.float32, cp.int32))
        if self._ray_storage is None or self._ray_storage.shape[1] < slots:
            capacity = ((slots+524287)//524288)*524288
            self._ray_storage = cp.empty((4, capacity), dtype=cp.int32)
        storage = self._ray_storage
        cells = storage[0, :slots]
        cells.fill(m)
        return (cells, storage[1, :slots].view(cp.float32),
                storage[2, :slots].view(cp.float32), storage[3, :slots])

    def _ordered_ranges(self, cells, m):
        # Unique secondary integer key removes any equal-key sorting ambiguity.
        ids=cp.arange(cells.size,dtype=cp.int64)
        order=cp.lexsort(cp.stack((ids,cells)))
        keys=cells[order]
        starts=cp.full(m,-1,dtype=cp.int32);ends=cp.full(m,-1,dtype=cp.int32)
        self._launch('ranges',cells.size,(keys,np.int32(cells.size),np.int32(m),starts,ends))
        return order,starts,ends

    def bind121(self, world, optics, anchor, center):
        if self.recorded or self.pending121 is not None or not (type(anchor) is tuple and len(anchor)==2 and
                all(type(k) is int and abs(k)<=2**20 for k in anchor)):
            raise ValueError('unconsumed world columns or unbounded chart')
        self.pending121=(world,optics,anchor,center.copy())

    def fuse(self, elevation_map, normal_map, points, R, t, new_map,
             position_noise=0., orientation_noise=0.):
        p=self.param;n=int(points.shape[0]);m=self.width*self.width
        if self.recorded:
            if not (0 < n <= (2**31-1)//3 and self.width == 293 and p.resolution == .04
                    and points.shape == (n, 3) and points.dtype == cp.float32
                    and R.shape == (3, 3) and R.dtype == cp.float32 and R.flags.c_contiguous
                    and t.shape == (3,) and t.dtype == cp.float32 and t.flags.c_contiguous
                    and p.enable_visibility_cleanup and not p.enable_drift_compensation):
                raise ValueError('T119 recording calibration or scan layout mismatch')
            # These arguments are unused by the single-origin CUDA specialization.
            world, optics, cx, cy = points, t, 0, 0
        else:
            if not (0<n<=48845 and self.width==293 and p.resolution==.04
                    and points.shape==t.shape==(n,3) and points.dtype==t.dtype==cp.float32
                    and t.flags.c_contiguous and R.shape==(3,3) and R.dtype==cp.float32
                    and (self.optimized or (bool(cp.array_equal(R, cp.eye(3, dtype=cp.float32)))
                         and bool(cp.isfinite(t).all()) and bool(cp.isfinite(points).all())))
                    and p.enable_visibility_cleanup and not p.enable_drift_compensation):
                raise ValueError('P106 registered local XYZ and per-hit origins required')
            if self.pending121 is None:
                raise ValueError('missing original P106 columns')
            (world,optics,(cx,cy),center),self.pending121=self.pending121,None
            if not (world.shape==optics.shape==(n,3) and world.dtype==optics.dtype==cp.float32
                    and world.flags.c_contiguous and optics.flags.c_contiguous):
                raise ValueError('world registration or origin order')
            if self.optimized:
                from .mapper_cuda import validate_scan
                validate_scan(cp, points, t, R, world, optics, center)
            elif not (bool(cp.all(cp.abs(world)<=65536.)) and bool(cp.all(cp.abs(optics)<=65536.))
                      and bool(cp.all(cp.any(world!=optics,axis=1)))
                      and bool(cp.array_equal(points,world-center)) and bool(cp.array_equal(t,optics-center))):
                raise ValueError('world registration or origin order')
        if elevation_map.dtype!=cp.float32 or normal_map.dtype!=cp.float32:
            raise ValueError('Deterministic fusion currently requires float32 maps')
        if not math.isfinite(float(p.resolution)) or p.resolution<=0 or p.max_ray_length<=0:
            raise ValueError('Deterministic fusion requires positive finite geometry')
        q=cp.asarray([p.resolution,p.sensor_noise_factor,p.mahalanobis_thresh,p.outlier_variance,
            p.min_valid_distance,p.max_height_range,p.ramped_height_range_a,p.ramped_height_range_b,
            p.ramped_height_range_c,p.drift_compensation_variance_inlier,p.traversability_inlier,
            float(p.enable_edge_sharpen),p.wall_num_thresh,p.initial_variance,p.max_ray_length,
            p.cleanup_cos_thresh,p.cleanup_step,p.max_variance],dtype=cp.float32)
        prior=elevation_map.copy();xyz=cp.empty((n,3),cp.float32);noise=cp.empty(n,cp.float32)
        cells=cp.empty(n,cp.int32);flags=cp.empty(n,cp.int32);errors=cp.empty(n,cp.float32)
        packed=cp.ascontiguousarray(points,dtype=cp.float32)
        extra = ()
        if not self.recorded:
            xy=cp.empty((n,2),cp.int32)
            extra = (world, np.int32(cx), np.int32(cy), xy)
        self._launch('prepare', n, (packed, R, t, q, *extra, prior, np.int32(n),
                                    np.int32(self.width), xyz, noise, cells, flags, errors))
        stats=cp.zeros(4,dtype=cp.float64)
        # Drift is disabled by both pinned calibrations. Preserve the entire return
        # vector, including the diagnostic inlier count, without the serial sum.
        if self.optimized:
            stats[1] = cp.count_nonzero(flags & 4)
            if self.recorded:
                # Retain T119's addition of +0, including signed-zero behavior.
                prior[0] += stats[3].astype(cp.float32)
        else:
            self.kernels['drift']((1,),(1,),(errors,flags,np.int32(n),np.int32(p.enable_drift_compensation),
                np.int32(p.min_height_drift_cnt),np.float32(position_noise),np.float32(orientation_noise),
                np.float32(p.position_noise_thresh),np.float32(p.orientation_noise_thresh),np.float32(p.max_drift),
                np.float32(p.drift_compensation_alpha),stats))
            prior[0] += stats[3].astype(cp.float32)
        order,starts,ends=self._ordered_ranges(cells,m)
        self._launch('reduce_points',m,(prior,xyz,noise,flags,order,starts,ends,np.int32(m),q,elevation_map,new_map))
        if p.enable_visibility_cleanup and n:
            steps=int(math.ceil(float(p.max_ray_length)/(float(p.resolution)/math.sqrt(2))))
            if steps>10000 or n*steps>2**31-1:
                raise ValueError('Visibility event capacity outside deterministic implementation bounds')
            slots=n*steps
            # Only cell ids are read unconditionally. Initialize those in a
            # coalesced pass, and fully populate each emitted payload in CUDA.
            ray_cells,upper,decrement,inflation = self._buffers(slots, m)
            fixed=elevation_map.copy()
            self._launch('emit_rays',n,(xyz,flags,t,q,world,optics,np.int32(cx),np.int32(cy),
                fixed,normal_map,new_map,np.int32(n),
                np.int32(self.width),np.int32(steps),ray_cells,upper,decrement,inflation))
            if self.optimized:
                from .mapper_cuda import active_events
                event_ids = active_events(cp, ray_cells, m)
            else:
                event_ids=cp.flatnonzero(ray_cells<m).astype(cp.int64,copy=False)
            active_cells=ray_cells[event_ids]
            event_order=cp.lexsort(cp.stack((event_ids,active_cells))) if event_ids.size else event_ids
            ordered_ids=event_ids[event_order]
            keys=active_cells[event_order];rs=cp.full(m,-1,cp.int32);re=cp.full(m,-1,cp.int32)
            self._launch('ranges',keys.size,(keys,np.int32(keys.size),np.int32(m),rs,re))
            self._launch('reduce_rays',m,(fixed,rs,re,ordered_ids,upper,decrement,inflation,np.int32(m),q,elevation_map))
        if not self.recorded:
            self.audit120=(xyz,noise,cells,flags,int(event_ids.size))
            # Indexed real writes only. Event id = retained row * steps + zero-based step.
            self.audit121=(xy,event_ids,active_cells,upper[event_ids],decrement[event_ids],inflation[event_ids])
        self._launch('metadata',n,(cells,flags,np.int32(n),np.int32(m),packed))
        points[...] = packed
        return stats
