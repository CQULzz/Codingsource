"""Experimental GPU-only support on a continuous grade, using measured neighbours.

The base orientation supplies a tangent hypothesis, never a measured cell.  The
centre is left out of both plane fits so an isolated return cannot certify itself.
The fit is evaluated at each beam's actual XY, not at a quantised cell centre.
"""
import numpy as np
import cupy as cp

# Native layout is (-x, -y) at 4 cm, with the mapper centre at [145, 145].
# Fit residuals relative to the SE(3) tangent. Two passes reject mixed heights.
# A candidate needs >=6 neighbours and a minor spatial stddev of >=3 cm.
_FIT = cp.RawKernel(r'''
extern "C" __global__ void fit(const float* residual, const bool* observed,
                               float* intercept, float* gx, float* gy, bool* valid) {
  const int i=blockDim.x*blockIdx.x+threadIdx.x;
  if(i>=291*291)return;
  const int row=i/291,col=i%291;
  float a=0.f,b=0.f,c=0.f;
  for(int pass=0;pass<2;++pass) {
    float n=0.f,sx=0.f,sy=0.f,sz=0.f,xx=0.f,xy=0.f,yy=0.f,xz=0.f,yz=0.f,zz=0.f;
    for(int di=-6;di<=6;++di)for(int dj=-6;dj<=6;++dj) {
      if((di==0&&dj==0)||di*di+dj*dj>36)continue;
      if(row+di<0||col+dj<0||row+di>=291||col+dj>=291)continue;
      const int j=i+291*di+dj;
      if(!observed[j])continue;
      float x=-.04f*di,y=-.04f*dj,z=residual[j];
      if(fabsf(z)>.03f||fabsf(z-(a+b*x+c*y))>(pass?.012f:.03f))continue;
      n+=1.f;sx+=x;sy+=y;sz+=z;
      xx+=x*x;xy+=x*y;yy+=y*y;xz+=x*z;yz+=y*z;zz+=z*z;
    }
    if(n<6.f)return;
    xx-=sx*sx/n;xy-=sx*sy/n;yy-=sy*sy/n;
    xz-=sx*sz/n;yz-=sy*sz/n;zz-=sz*sz/n;
    float det=xx*yy-xy*xy;
    if(det<=0.f||.5f*(xx+yy-hypotf(xx-yy,2.f*xy))<n*.0009f)return;
    b=(xz*yy-yz*xy)/det;c=(yz*xx-xz*xy)/det;a=(sz-b*sx-c*sy)/n;
    if(pass && (fabsf(a)>.020f || b*b+c*c>.01f || zz-b*xz-c*yz>n*.000064f))return;
  }
  intercept[i]=a;gx[i]=b;gy[i]=c;valid[i]=true;
}''', 'fit', options=('--std=c++11', '--fmad=false'))


def classify(z, observed, rejected, world, registered_xy, anchor, base):
    """Return current support, current veto, physical conflicts and diagnostics."""
    if (z.shape != (291,291) or z.dtype != cp.float32 or not np.isfinite(base).all()
            or not np.allclose(base[:3,:3].T@base[:3,:3], np.eye(3), atol=1.e-5)
            or base[2,2] < np.cos(np.deg2rad(15.))):
        raise ValueError('local_plane requires a valid base pose within the 15 degree study envelope')
    ax, ay = (-base[:2,2]/base[2,2]).astype(np.float32)
    x, y = (cp.float32(a*.04)+(145-cp.arange(291,dtype=cp.float32))*.04 for a in anchor)
    tangent = cp.float32(base[2,3]) + ax*(x[:,None]-cp.float32(base[0,3])) + ay*(y[None,:]-cp.float32(base[1,3]))
    delta = cp.ascontiguousarray(z-tangent)
    a, b, c = (cp.zeros_like(delta) for _ in range(3))
    valid = cp.zeros_like(observed, order='C')
    _FIT(((z.size+127)//128,), (128,), (delta, cp.ascontiguousarray(observed), a, b, c, valid))
    gx, gy = b+ax, c+ay
    inv_norm = cp.reciprocal(cp.sqrt(1+gx*gx+gy*gy))
    valid &= (inv_norm >= np.cos(np.deg2rad(15.)))
    residual = (delta-a)*inv_norm
    # An uncertain fitted surface never turns into support. Tangent disagreement
    # without a valid fit is a veto, not a claim of a permanent physical obstacle.
    hard = valid & ((residual < -.02) | ((residual > .02) & (residual < .885)))
    uncertain = ~valid & (cp.abs(delta)*base[2,2] > .02)
    overhead = valid & (residual >= .885)

    ij = 145-(registered_xy-cp.asarray(anchor,dtype=cp.int32))
    selected = cp.all((ij>=0) & (ij<291), axis=1)
    i,j = ij[selected].T
    hits = world[selected]
    local = valid[i,j]
    # Even a beam rejected by the mapper can veto a plausible floor posterior.
    predicted = tangent[i,j]+a[i,j]+gx[i,j]*(hits[:,0]-x[i])+gy[i,j]*(hits[:,1]-y[j])
    dz = (hits[:,2]-predicted)*inv_norm[i,j]
    conflict = local & ((dz < -.02) | ((dz > .02) & (dz < .885)))
    hard[i[conflict],j[conflict]] = True
    guard = local & (dz>=.885) & (dz<=1.)
    overhead[i[guard],j[guard]] = True
    unanchored = ~local & ((dz < -.02) | ((dz > .02) & (dz <= 1.)))
    uncertain[i[unanchored],j[unanchored]] = True
    obstacle = hard | rejected | overhead | uncertain
    direct = valid & observed & ~obstacle & (cp.abs(residual)<=.02)
    attributes = {k:cp.where(valid, layer, cp.float32(cp.nan)) for k,layer in
                  [('slope_x',gx),('slope_y',gy),('residual',residual)]}
    attributes['plane_valid'] = valid
    counts = dict(raw_height_veto_hits=int(conflict.sum()), raw_clearance_hits=int(guard.sum()),
                  raw_uncertain_hits=int(unanchored.sum()), plane_cells=int(valid[25:-25,25:-25].sum()),
                  pose_gradient=[float(ax),float(ay)])
    return direct, obstacle, hard, overhead, attributes, counts
