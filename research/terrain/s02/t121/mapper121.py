"""T121/1. No live imports here. CUDA-only in an independently admitted process."""
from ..t119.cuda119 import (need,exact,PROFILE,AUX,BASE,BRIDGE,METHODS,KERNELS,PINS,
                           FilterData,module,quality,context)
from ..t119.contract119 import cell
from io import BytesIO
from pathlib import Path
from types import SimpleNamespace
import ast,json,threading

FUSION='c0d1e1c1a5c404b6aaeb163a5b528793c1e39f8f214ec91355f739d5efbddd4e'
def verify_fusion():
    f=Path(__file__).with_name('fusion121.py')
    need(f.resolve(strict=True)==f,'redirected fusion')
    return exact(f.read_bytes(),FUSION)

def make_mapper(src,profile,aux,cp,np):
    # No ROS, plugins, shell, images, semantic fusion or default path lookup.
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
    m.anchor121=(0,0)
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
        need(a.shape==m.deterministic_fusion.audit120[0].shape,'row count changed')
        m.last_bins=a.copy()
    m.semantic_map=SimpleNamespace(shift_map_xy=lambda delta:None,update_layers_pointcloud=no_extra)
    # Expose Python ints for the version-dependent roll/slice ABI. Keep move_to's
    # actual sign and delta. Move the retained normals with the same map, once.
    def shift120(delta_pixel):
        ij=tuple(map(int,delta_pixel.astype(cp.int32).get()))
        m.applied_shift120=ij
        if not any(ij):return
        with m.map_lock:
            for name,pad in (('elevation_map',0.),('observation_stamps',cp.nan),('normal_map',0.)):
                a=cp.roll(getattr(m,name),ij,axis=(1,2))
                m.pad_value(a,ij,value=pad)
                setattr(m,name,a)
            m.pad_value(m.elevation_map,ij,idx=1,value=m.initial_variance)
    m.shift_map_xy=shift120
    exact(src[BASE+'deterministic_fusion.py'],PINS[BASE+'deterministic_fusion.py'])
    fusion_scope={'__name__':'t121_pinned_fusion'}
    exec(compile(verify_fusion(),'fusion121.py','exec',dont_inherit=True),fusion_scope)
    m.deterministic_fusion=fusion_scope['DeterministicFusion'](p)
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

def _count(cp,idx):
    if not idx.size:return cp.zeros((293,293),cp.int64)
    return cp.bincount(idx,minlength=293**2).reshape(293,293)

def map121(cp,np,m,kernels,batch,columns):
    # One integer lattice at the package START. No conversion through FP32 local bins.
    import math
    x,y,yaw=batch.start_pose
    anchor=cell(x,y)
    need(max(map(abs,anchor))<=2**20,'chart magnitude')
    before_i=np.asarray(m.anchor121,dtype='i8')
    origin=np.asarray(anchor,dtype='i8')
    delta=tuple(map(int,origin-before_i))
    need(bool(cp.array_equal(m.center[:2],cp.asarray(.04*before_i,dtype=cp.float32))),
         'foreign chart')
    # move_to keeps the repository's Z shift and calls the same all-layer roll.
    # Supply an exact *target slot centre*, not a fractional pose for ties-to-even.
    position=cp.asarray((anchor[0]*.04,anchor[1]*.04,batch.body_z),dtype=cp.float64)
    c,s=math.cos(yaw),math.sin(yaw)
    m.move_to(position,cp.asarray(((c,-s,0.),(s,c,0.),(0.,0.,1.)),dtype=cp.float32))
    need(m.applied_shift120==tuple(-k for k in delta),'wrong map shift')
    m.center[:2]=position[:2].astype(cp.float32)
    m.anchor121=anchor
    if batch.index:
        m.update_time()
        m.update_variance()
    ctr=m.center.get().astype('d')
    need(tuple(np.rint(ctr[:2]/.04).astype('i8'))==anchor and np.max(abs(ctr[:2]-.04*origin))<.0001
         and np.max(abs(ctr[:2]-np.asarray((x,y))))<=.02001
         and abs(ctr[2]-batch.body_z)<1.e-5,'absolute shift')
    low=tuple(int(i)-120 for i in origin)
    before=m.observation_stamps[0].copy()
    world,o=columns['xyz'],columns['origins']
    need(world.shape==o.shape==(batch.count,3) and world.dtype==o.dtype==cp.float32
         and world.flags.c_contiguous and o.flags.c_contiguous and
         bool(cp.isfinite(world).all()) and bool(cp.isfinite(o).all()),'registered ABI')
    # input_pointcloud strips NaN rows. Reject them above so point and origin ids never diverge.
    # The unmodified shift_translation_to_map_center(t) subtracts center from EACH row of t.
    m.deterministic_fusion.bind121(world,o,anchor,m.center)
    origins=o.copy()
    m.input_pointcloud(cp.ascontiguousarray(world-m.center),['x','y','z'],
        cp.eye(3,dtype=cp.float32),origins,0.,0.,observation_stamp=batch.begin_ns/1.e9)
    xyz,noise,cells,flags,event_count=m.deterministic_fusion.audit120
    need(bool(cp.array_equal(xyz,world-m.center)) and bool(cp.array_equal(origins,o-m.center)),
        'mismatched origin sequence or repeated translation')
    valid=m.elevation_map[2]>.5
    fresh=valid&(m.new_map[2]>0)
    stamp=m.observation_stamps[0]
    need(bool(cp.all(cp.where(fresh,stamp==batch.begin_ns/1.e9,
         (stamp==before)|(cp.isnan(stamp)&cp.isnan(before))))) and
         bool(cp.all(~valid|(cp.isfinite(stamp)&(stamp>=0)&(stamp<=batch.begin_ns/1.e9)))),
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
    world=world.astype(cp.float64)
    native=m.last_bins
    need(native.shape==world.shape,'point metadata order')
    active=native[:,2]==1
    ids=native[active,0].astype(cp.int64)
    denied=flags & 56
    actual=denied==8
    need(bool(cp.all(active==((flags&2)!=0))) and bool(cp.array_equal(ids,cells[active]))
         and bool(cp.all(cp.where(active,(denied==8)|(denied==16)|(denied==32),denied==0)))
         and bool(cp.all((native[:,1]==1)==((flags&1)!=0)))
         and bool(cp.all(_count(cp,cells[actual])==m.new_map[2])),'incomplete reductions')
    absolute_xy=m.deterministic_fusion.audit121[0]
    # Independent residual test on all rows, including rejected and off-map hits.
    # Avoid quantizing p again for either the direct layer or raw veto.
    residual=world[:,:2]*25.-absolute_xy.astype(cp.float64)
    need(m.deterministic_fusion.pending121 is None and
         bool(cp.all((residual>=-.5)&(residual<.5))),'absolute address mismatch')
    rel=absolute_xy.astype(cp.int64)-cp.asarray(origin)
    inner=cp.all((rel>=-145)&(rel<=145),axis=1)
    need(bool(cp.all(active==(inner&((flags&1)!=0)))) and
         bool(cp.all(cells[~active]==293**2)),'guard/address mismatch')
    exp=absolute_xy[active]
    real=cp.stack((ids//293,ids%293),axis=1)-146+cp.asarray(origin)
    need(bool(cp.all(real==exp)),'wrong active world address')
    other=(real!=exp).any(axis=1)|(cp.abs(world[active,2])>.04)
    need(bool(cp.all(_count(cp,ids)==m.new_map[4])),'incomplete candidate bins')
    # Accepted id is exact here, no inference from the number of candidates.
    # The previous mixed-address channel stays empty on conforming T121 updates.
    assigned=actual[active]
    conflicts=assigned & (real!=exp).any(axis=1)
    same=fresh&(_count(cp,ids[assigned&~other])>0)
    ambiguous=absolute((_count(cp,ids[conflicts])>0)[1:-1,1:-1][::-1,::-1],145)
    certain=absolute(same[1:-1,1:-1][::-1,::-1],145)
    renew=absolute(fresh[1:-1,1:-1][::-1,::-1],145)
    bad=(world[:,2]<-.04)|((world[:,2]>.04)&(world[:,2]<.885))
    bins=absolute_xy[bad].get()
    hit_hard=frozenset((int(a),int(b)) for a,b in bins)
    # Preserve the outer 25-cell veto halo as well as the inner usable crop.
    occupied=absolute(unsafe,145)
    raw=absolute(cp.isfinite(z[25:-25,25:-25]),120)
    accepted=absolute(fresh[26:-26,26:-26][::-1,::-1],120)
    measured=absolute(obs[25:-25,25:-25],120)
    contexts=absolute(support,120)
    src=cp.where(valid,cp.rint(stamp*10),-1).astype(cp.int64)[26:-26,26:-26].get()
    stamps={q:int(src[q[0]-low[0],q[1]-low[1]])*100000000 for q in raw}
    need(accepted<=raw and measured<=raw and all(0<=stamps[q]<=batch.begin_ns and
         (stamps[q]==batch.begin_ns)==(q in accepted) for q in raw),'world source attribution')
    return (low,raw,accepted,measured,stamps,hit_hard,occupied,contexts,tensor,
            (tuple(map(float,ctr)),int(valid.sum()),int(fresh.sum()),int(m.new_map[2].sum()),
             int(other.sum()),delta,int(conflicts.sum()),event_count,anchor),renew,certain,ambiguous)

