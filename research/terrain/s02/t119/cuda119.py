"""BV XYZ-only adapter. Executable only in a separately signed CUDA worker.
Imports neither CuPy nor torch here. The original fusion and HT calls have no host fallback.
"""
from .contract119 import need,PROFILE,AUX,MODEL,WEIGHT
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

def make_mapper(src,profile,aux,cp,np):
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

def map119(cp,np,m,kernels,f,d,local):
    car=d['vehicle'];lid=d['sensor']
    m.move_to(cp.asarray(car[:3,3]),cp.asarray(car[:3,:3]))
    if f.i:
        m.update_time()
        m.update_variance()
    ctr=m.center.get().astype('d')
    origin=np.rint(ctr[:2]/.04).astype('i8')
    need(np.max(abs(ctr[:2]-.04*origin))<.0001 and
         np.max(abs(ctr[:2]-car[:2,3]))<=.02001 and abs(ctr[2]-car[2,3])<1.e-5,'grid drift')
    low=tuple(int(i)-120 for i in origin)
    before=m.observation_stamps[0].copy()
    m.input_pointcloud(cp.asarray(local,dtype=cp.float32),['x','y','z'],
        cp.ascontiguousarray(cp.asarray(lid[:3,:3],dtype=cp.float32)),
        cp.asarray(lid[:3,3],dtype=cp.float32).copy(),0.,0.,observation_stamp=f.start_ns/1.e9)
    valid=m.elevation_map[2]>.5
    fresh=valid&(m.new_map[2]>0)
    stamp=m.observation_stamps[0]
    need(bool(cp.all(cp.where(fresh,stamp==f.start_ns/1.e9,
         (stamp==before)|(cp.isnan(stamp)&cp.isnan(before))))) and
         bool(cp.all(~valid|(cp.isfinite(stamp)&(stamp>=0)&(stamp<=f.start_ns/1.e9)))),
         'source renewal')
    # Map axes are native (X,Y). HT is (-X,-Y), unlike published [Y,X].
    z=cp.ascontiguousarray(m.get_elevation()[::-1,::-1])
    v=cp.ascontiguousarray(m.get_variance()[::-1,::-1])
    need(z.dtype==v.dtype==cp.float32 and v.shape==z.shape==(291,291) and
         bool(cp.all(cp.isfinite(v)&(v>=0))) and
         bool(cp.array_equal(cp.isfinite(z),valid[1:-1,1:-1][::-1,::-1])),'mapper ABI')
    ground,obs,reject=quality(cp,z,v)
    # Horizontal registered Indoor only. Finite rejections stay occupied context.
    # A missing height never becomes measured even when the nearest tensor is finite.
    rz=z.astype(cp.float64)
    unsafe=reject|((rz>.04)&(rz<.885))|(rz<-.04)
    wall=cp.where(unsafe,z,cp.float32(cp.nan))
    above=cp.isfinite(z)&(rz>=.885)
    obs=obs&~unsafe&~above
    reject=reject|above
    tensor,support=context(cp,np,kernels,ground,obs,reject,wall)
    def absolute(mask,offset):
        ij=cp.argwhere(mask).get()
        return frozenset((int(origin[0])+offset-int(a),int(origin[1])+offset-int(b)) for a,b in ij)
    world=cp.asarray(np.ascontiguousarray(f.points['p']),dtype=cp.float64)
    native=m.last_bins
    need(native.shape==world.shape,'point metadata order')
    active=native[:,2]==1
    ids=native[active,0].astype(cp.int64)
    exp=cp.floor(world[active,:2]/.04+.5).astype(cp.int64)
    real=cp.stack((ids//293,ids%293),axis=1)-146+cp.asarray(origin)
    need(bool(cp.all(cp.abs(world[active,:2]-real*.04)<=.0201)),'native assignment bound')
    other=(real!=exp).any(axis=1)|(cp.abs(world[active,2])>.04)
    all_counts=cp.bincount(ids,minlength=293**2).reshape(293,293)
    need(bool(cp.all(all_counts==m.new_map[4])),'incomplete candidate bins')
    outside_counts=cp.bincount(ids[other],minlength=293**2).reshape(293,293)
    # If the accepted count exceeds all non-matching candidates, some accepted
    # point was certainly in the ground band of this exact world cell.
    same=fresh&(m.new_map[2]>outside_counts)
    certain=absolute(same[1:-1,1:-1][::-1,::-1],145)
    renew=absolute(fresh[1:-1,1:-1][::-1,::-1],145)
    bad=(world[:,2]<-.04)|((world[:,2]>.04)&(world[:,2]<.885))
    bins=cp.floor(world[bad,:2]/.04+.5).astype(cp.int64).get()
    hit_hard=frozenset((int(a),int(b)) for a,b in bins)
    # Preserve the outer 25-cell veto halo as well as the inner usable crop.
    occupied=absolute(unsafe,145)
    raw=absolute(cp.isfinite(z[25:-25,25:-25]),120)
    accepted=absolute(fresh[26:-26,26:-26][::-1,::-1],120)
    measured=absolute(obs[25:-25,25:-25],120)
    contexts=absolute(support,120)
    src=cp.where(valid,cp.rint(stamp*10),-1).astype(cp.int64)[26:-26,26:-26].get()
    stamps={q:int(src[q[0]-low[0],q[1]-low[1]])*100000000 for q in raw}
    need(accepted<=raw and measured<=raw and all(0<=stamps[q]<=f.start_ns and
         (stamps[q]==f.start_ns)==(q in accepted) for q in raw),'world source attribution')
    return (low,raw,accepted,measured,stamps,hit_hard,occupied,contexts,tensor,
            (tuple(map(float,ctr)),int(valid.sum()),int(fresh.sum()),int(m.new_map[2].sum()),
             int(other.sum())),renew,certain)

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

def predict119(torch,net,x,device):
    need(isinstance(x,torch.Tensor) and x.device==device and x.dtype==torch.float32
         and x.is_contiguous() and tuple(x.shape[1:])==(1,51,51) and 1<=len(x)<=8
         and bool(torch.isfinite(x).all()) and not net.training and
         not torch.is_autocast_enabled() and all(p.device==device for p in net.state_dict().values()),
         'CUDA FP32 HT8 only')
    with torch.inference_mode():
        logits=net(x)
        need(logits.device==device and logits.dtype==torch.float32
             and tuple(logits.shape)==(len(x),8,2,1,1),'eight directions, two classes')
        p=torch.softmax(logits,dim=2)[:,:,1,0,0].contiguous()
        need(p.device==device and p.dtype==torch.float32 and p.shape==(len(x),8),'probability shape')
    return p
