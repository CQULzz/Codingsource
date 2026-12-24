"""GPU-only XYZ mapper, HT context and strict student loader.
Adapted from CQULzz/Codingsource 148492c research/terrain/s02/t119/cuda119.py
and contract119.py. Sources below are read-only and checked before loading.
"""
PROFILE='00dc38c5c963f14606a64afd436822d97adac7065105d8cfd89ea34bf98d7e63'
AUX='465c88d472cf864ec00c8a84e4b605fca864fefa1d9998e68e4533282b924289'
MODEL='1e5a061196c21718ba377589f466cb723df4f136051ab871cc547e4f29e23c3c'
WEIGHT='0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4'

def need(ok,msg):
    if not ok: raise ValueError(msg)

from hashlib import sha256
from types import SimpleNamespace,ModuleType
from pathlib import Path
from io import BytesIO
import ast,json,pickle,threading

BASE='cmu_mapper_20261110/src/elevation_mapping_cupy_2204/elevation_mapping_cupy/script/elevation_mapping_cupy/'
BRIDGE='HT_Explo_review/tools/ht_cupy_bridge/'
PINS={
 BASE+'elevation_mapping.py':'f66637c47a73b95a41606f66a99ff5d033ad1eaed497546547f67d9107d7d66e',
 BASE+'deterministic_fusion.py':'df7e7e71460a836f8f0361442058586f1fc6e4e87087754013e776d8531bd0bb',
 BASE+'kernels/custom_kernels.py':'b2b34821f8c605af872c355665f729915b2aaf9c5d9c0c6720a54cc841ee064c',
 BASE+'traversability_filter.py':'252c63ebd754bbbdb81cc8d1b90a648a443871168d4dad5b1ffb3841da7ff059',
 BRIDGE+'model.py':MODEL,
 BRIDGE+'cuda_ht_context.py':'549f70710bb389144d1acb9cc0268dd81fd482d6232bb892195941dc76140f1d'}
KERNELS=('prepare','ranges','drift','reduce_points','emit_rays','reduce_rays','metadata')
CTX=('vertical','horizontal','vertical_support','horizontal_support')
METHODS={'move_to','pad_value','shift_map_xy','shift_map_z','shift_translation_to_map_center',
         'update_map_with_kernel','update_time','update_variance','input_pointcloud',
         'process_map_for_publish','get_elevation','get_variance','update_normal'}

def exact(blob,h):
    need(type(blob) is bytes and sha256(blob).hexdigest()==h,'unbound source or asset')
    return blob

def sources119(root):
    base=Path(root)
    need(base.is_absolute() and base.resolve(strict=True)==base,'source root')
    out={}
    for k,h in PINS.items():
        p=base/k
        need(p.resolve(strict=True)==p and p.is_file(),'source redirect')
        out[k]=exact(p.read_bytes(),h)
    return out

def module(src,k):
    obj=ModuleType('bv119_'+Path(k).stem)
    exec(compile(exact(src[k],PINS[k]),k,'exec',dont_inherit=True),vars(obj))
    return obj

class FilterData(pickle.Unpickler):
    def find_class(self,mod,name):
        import numpy as np
        import _codecs
        return {('numpy.core.multiarray','_reconstruct'):np.core.multiarray._reconstruct,
                ('numpy','ndarray'):np.ndarray,('numpy','dtype'):np.dtype,
                ('_codecs','encode'):_codecs.encode}[mod,name]

def make_mapper(src,profile,aux,cp,np,*,optimized=False):
    # Keep the pinned project methods unchanged. No ROS, plugins, shell, images, semantic
    # fusion or default path lookup. Only the actual XYZ code and its GPU dependencies.
    cfg=json.loads(exact(profile,PROFILE))['config']
    p=SimpleNamespace(**{k:v for k,v in cfg.items() if k not in ('plugin_config_file','weight_file')})
    need(p.cell_n==293 and p.resolution==.04 and p.true_cell_n==291 and
         p.enable_deterministic_fusion and p.enable_visibility_cleanup and p.enable_edge_sharpen
         and not p.enable_overlap_clearance and not p.enable_drift_compensation,'profile')
    path=BASE+'elevation_mapping.py'
    klass,=[node for node in ast.parse(exact(src[path],PINS[path])).body
            if isinstance(node,ast.ClassDef) and node.name=='ElevationMap']
    klass.body=[v for v in klass.body if isinstance(v,ast.FunctionDef) and v.name in METHODS]
    need({v.name for v in klass.body}==METHODS,'missing method')
    scope=dict(cp=cp,xp=cp,np=np)
    future=ast.parse('from __future__ import annotations').body[0]
    exec(compile(ast.Module(body=[future,klass],type_ignores=[]),path,'exec',dont_inherit=True),scope)
    m=scope['ElevationMap']()
    n=p.cell_n
    m.param=p;m.data_type=cp.float32;m.cell_n=n;m.resolution=p.resolution
    m.initial_variance=p.initial_variance;m.map_lock=threading.Lock()
    m.center=cp.zeros(3,cp.float32)
    m.elevation_map=cp.zeros((7,n,n),cp.float32)
    m.elevation_map[1]=p.initial_variance;m.elevation_map[3]=1.
    m.normal_map=cp.zeros((3,n,n),cp.float32)
    m.new_map=cp.zeros_like(m.elevation_map)
    m.observation_stamps=cp.full((1,n,n),cp.nan,cp.float64)
    m.traversability_input=cp.zeros((n,n),cp.float32)
    m.traversability_mask_dummy=cp.zeros_like(m.traversability_input)
    m.mean_error=m.additive_mean_error=0.
    def no_extra(a,ch,*args):
        need(a.shape[1]==3 and not ch,'XYZ only')
        # Original metadata kernel has now overwritten the internal point copy with
        # (native bin, valid, inside). No geometric re-projection or second fusion.
        m.last_bins=a.copy()
    m.semantic_map=SimpleNamespace(shift_map_xy=lambda delta:None,update_layers_pointcloud=no_extra)
    # T121 roll also carries normals and uses Python ints for CuPy 12 slices.
    def shift_xy(delta):
        shift = tuple(map(int, delta.astype(cp.int32).get()))
        if not any(shift):
            return
        with m.map_lock:
            for name,pad in (('elevation_map',0.),('observation_stamps',cp.nan),('normal_map',0.)):
                a=cp.roll(getattr(m,name),shift,axis=(1,2))
                m.pad_value(a,shift,value=pad)
                setattr(m,name,a)
            m.pad_value(m.elevation_map,shift,idx=1,value=m.initial_variance)
    m.shift_map_xy=shift_xy
    m.deterministic_fusion=module(src,BASE+'deterministic_fusion.py').DeterministicFusion(p)
    need(tuple(m.deterministic_fusion.kernels)==KERNELS,'unexpected fusion graph')
    custom=module(src,BASE+'kernels/custom_kernels.py')
    m.dilation_filter_kernel=custom.dilation_filter_kernel(n,n,p.dilation_size)
    m.normal_filter_kernel=custom.normal_filter_kernel(n,n,p.resolution)
    v=FilterData(BytesIO(exact(aux,AUX))).load()
    w=[v['conv'+s+'.weight'] for s in ('1','2','3','_final')]
    need(all(isinstance(z,np.ndarray) and z.shape==shape and np.isfinite(z).all()
             for z,shape in zip(w,[(4,1,3,3)]*3+[(1,12,1,1)])),'mapper parameter')
    # Explicit project CuPy convolution is only for internal drift/visibility inliers.
    # Layer 3 is NEVER used for an eight-head decision.
    if optimized:
        from .mapper_cuda import make_filter
        m.traversability_filter = make_filter(cp, w)
    else:
        m.traversability_filter=module(src,BASE+'traversability_filter.py').get_filter_cupy(*w)
    return m

def quality(cp,z,v):
    """GPU form of elevation_quality's radius-one, balanced, edge-preserving reference."""
    obs=cp.isfinite(z)&cp.isfinite(v)&(v>=0)&(v<=.25)
    h=cp.where(obs,z,cp.float32(cp.nan))
    def adjacent(a):
        pad=cp.pad(a,1,constant_values=cp.nan)
        return {(x,y):pad[1+x:292+x,1+y:292+y] for x in (-1,0,1) for y in (-1,0,1)}
    count=cp.zeros_like(z,dtype=cp.uint8)
    near=cp.zeros_like(obs)
    lo=cp.full_like(z,cp.inf);hi=-lo
    for (x,y),b in adjacent(h).items():
        if not (x or y):continue
        known=cp.isfinite(b)
        count+=known
        near|=known&(cp.abs(b-h)<.12)
        lo=cp.minimum(lo,cp.where(known,b,cp.inf));hi=cp.maximum(hi,cp.where(known,b,-cp.inf))
    obs &= ~((v>=.075**2)&(count>=6)&~near&(hi-lo<=.04))
    h=cp.where(obs,z,cp.float32(cp.nan))
    a=adjacent(h)
    edge=cp.zeros_like(obs);count.fill(0)
    num=cp.zeros_like(h);den=cp.zeros_like(h)
    for (x,y),b in a.items():
        delta=b-h;ad=cp.abs(delta);op=a[-x,-y]
        known=cp.isfinite(b)&obs
        edge|=known&(ad>=.075)
        balanced=known&cp.isfinite(op)
        edge|=balanced&(ad<=.005)&(cp.abs(op-h)>=.015)
        count+=balanced
        take=balanced&(ad<.075)
        diff=cp.where(take,delta,cp.float32(0))
        weight=cp.exp(-.5*((x*.04)**2+(y*.04)**2)/.045**2-.5*diff**2/.020**2).astype(cp.float32)*take
        num+=weight*cp.where(known,b,cp.float32(0));den+=weight
    adj=cp.clip(num/cp.where(den>0,den,cp.float32(1))-h,-.020,.020)
    blend=cp.clip((cp.sqrt(cp.maximum(v,0))-.005)/.020,0.,1.)
    out=cp.where(obs&(count>=5)&~edge,h+adj*blend,h)
    return out.astype(cp.float32),obs,cp.isfinite(z)&~obs

def context_module(cp,src):
    source=module(src,BRIDGE+'cuda_ht_context.py').SOURCE
    raw=cp.RawModule(code=source,options=('--std=c++11','--fmad=false'))
    return tuple(raw.get_function(k) for k in CTX)

def context(cp,np,kernels,z,obs,reject,wall):
    # Exact project nearest-point tie order. No fabricated terrain or hole repair.
    if not bool(obs.any()):return None,cp.zeros((241,241),cp.bool_)
    nearest=cp.empty(z.shape,cp.int32);height=cp.empty_like(z)
    near=cp.empty_like(obs);unknown=cp.empty_like(obs)
    mean=cp.empty_like(z);bad=cp.empty_like(obs);support=cp.empty_like(obs)
    inferred=cp.zeros_like(obs)
    axes=(np.int32(291),)*2;grid=((291*291+255)//256,)
    kernels[0](((291+127)//128,),(128,),(obs,wall,nearest,*axes))
    kernels[1](grid,(256,),(z,wall,reject,nearest,inferred,z,height,near,unknown,*axes,np.float64(.04)))
    kernels[2](grid,(256,),(near,unknown,mean,bad,*axes))
    kernels[3](grid,(256,),(mean,bad,support,*axes))
    need(bool(cp.isfinite(height).all()),'nonfinite context')
    return height,support[25:-25,25:-25]


def student119(torch,src,blob,device):
    # One exact release. No CPU decoder path, wrapper stripping, BN folding or partial load.
    exact(blob,WEIGHT)
    with torch.cuda.device(device):
        values=torch.load(BytesIO(blob),weights_only=True,map_location=device)
    with torch.cuda.device(device),torch.device(device):
        netdef=module(src,BRIDGE+'model.py')
        net=netdef.HTStudent8Direction(gradient_std_m=.115837)
        want=net.state_dict()
        need(values.keys()==want.keys() and net.receptive_field==51 and net.direction_count==8
             and net.class_count==2,'checkpoint names, order or architecture')
        for name,a in values.items():
            b=want[name]
            need(isinstance(a,torch.Tensor) and a.device==b.device==device
                 and a.shape==b.shape and a.dtype==b.dtype and a.is_contiguous()
                 and bool(torch.isfinite(a).all()),'checkpoint field '+name)
        net.load_state_dict(values,strict=True)
        net.eval()
        for name,x in net.state_dict().items():
            need(x.device==device and torch.equal(x,values[name]),'not installed '+name)
        need(torch.equal(net.conv_grad.weight,netdef.GRADIENT_KERNEL),'gradient basis')
        return net

