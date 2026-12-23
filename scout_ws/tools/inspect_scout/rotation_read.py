"""Read original real86 CDR and raw rotated network outputs independently.
No live imports, no inference, no planning, no interpolation, no execution.
The final verification against the external scores ledger is a distinct pass.
"""
from collections import defaultdict, Counter
from math import dist,ceil,floor,fsum,pi,remainder,tau
from hashlib import sha256
from pathlib import Path
from importlib.util import module_from_spec,spec_from_file_location
from types import ModuleType
import json,sys
import numpy as np
from draw import WS,OUT,require
from garage_hits import CDR
from door_run import aligned,digest
from indoor391_map import read_wire

D=WS/'evidence/perception/rotation_consistency_v1'
RUN=D/'trials/rotation.6664aohq'
ROOT=Path('/mnt/data/scout_research_20261219/real86.3mx6dmo1')
FROZEN=WS/'evidence/perception/real_second_full.vX2DyW3E/nav_03e7c3b'
NAME='rotation198'
S=.04
N=241
FLAGS=('ph','me','v','ob','hard','fresh')
VECTORS=((1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1),(0,-1),(1,-1))
OFF=((12,0),(9,9),(0,12),(-9,9),(-12,0),(-9,-9),(0,-12),(9,-9))
PIN={RUN/'sealed.json':'ec080f0d2f6d85b6d2d58a7ae15d4f1faa4fc231bd8ca947221b37a842ab2a5e',
     ROOT/'sealed.json':'81e1d66ec3525447332e316f6744bedc9c0897e10d0b796d0f2686de693192d9',
     ROOT/'manifest.json':'2e174e23f2bd920186ada5d84b7e73334fdbff05e78577742fe69655ebbd352c',
     ROOT/'frames.jsonl':'f9f8360b775bf79205445090e8c847e2537d50e21f779245b5fab53565d8ef08',
     D/'PROTOCOL.md':'703efc5cf1ab25c679649fc5659a48f1de8899c074dcfe4ea5ba7d671db0e618'}
def uid(p):return str(p.relative_to(WS) if p.is_relative_to(WS) else p)
def read(p):return json.loads(p.read_bytes())
def h(a):return sha256(a.tobytes()).hexdigest()
def same(a,b):return a.dtype==b.dtype and a.shape==b.shape and a.tobytes()==b.tobytes()
def put(p,x):p.write_text(json.dumps(x,ensure_ascii=False,allow_nan=False,indent=1)+'\n')

def inputs():
    for p,z in PIN.items():require(digest(p)==z,'unrecognized input '+str(p))
    seal=read(RUN/'sealed.json');manifest=read(ROOT/'manifest.json');original=read(ROOT/'sealed.json')
    require(seal['zero_pass'] and not original['source_drift'] and
            all(digest(RUN/p)==z for p,z in seal['files'].items()) and
            seal['preflight_sha']==digest(D/'preflight.json') and seal['baseline_sha']==digest(D/'basis.json'),
            'archived inputs or outputs changed')
    require(read(RUN/'device.json')['tf32']==[False,False],'recorded precision')
    # Load only frozen, hash-bound geometry, bypassing the package's planner imports.
    mod='rotation_frozen';base='src/scout_navigation/scout_navigation'
    pkg=ModuleType(mod);pkg.__path__=[str(FROZEN/base)];sys.modules[mod]=pkg
    used={}
    for stem in ['lattice','motion']:
        rel=base+'/'+stem+'.py';p=FROZEN/rel
        require(digest(p)==manifest['source_sha256'][rel]==original['sha256'][rel],'motion source binding')
        used[rel]=digest(p)
        spec=spec_from_file_location(mod+'.'+stem,p);obj=module_from_spec(spec)
        sys.modules[spec.name]=obj;setattr(pkg,stem,obj);spec.loader.exec_module(obj)
    require(obj.T.OFF==OFF and obj.T.S==S,'front reader convention')
    return obj,dict(archives={uid(p):z for p,z in PIN.items()},geometry=used,trial=seal,recorded_device=read(RUN/'device.json'),
                    model=manifest['model_sha256'],weights=manifest['weight_sha256'])

def raw_frame(v,row):
    ns=row['ns'];require(row['frame']==v and set(row['sha256'])=={'actions','global_path','ht','navigation_status','odom','path','detail'},'six CDR plus detail')
    p=ROOT/'frames'/f'{v:04}';pack={}
    for key,ref in row['sha256'].items():
        src=ROOT/'detail'/f'{v:04}.npz' if key=='detail' else p/(key+'.cdr')
        require(digest(src)==ref,'wire SHA '+key)
        if key=='detail':
            with np.load(src,allow_pickle=False) as z:d={k:z[k] for k in z.files}
        elif key=='ht':
            c=CDR(src.read_bytes(),ns)
            res,lx,ly,cx,cy,cz,qx,qy,qz,qw=[c.number('d') for _ in range(10)]
            require((res,lx,ly,qx,qy,qz,qw)==(S,S*N,S*N,0,0,0,1),'grid geometry')
            keys=[c.string() for _ in range(c.number('I'))]
            require(keys==['h',*FLAGS,*[f's{i}' for i in range(8)]] and
                    [c.string() for _ in range(c.number('I'))]==['h'] and c.number('I')==len(keys),'input layers')
            layers={}
            for k in keys:
                dims=[(c.string(),c.number('I'),c.number('I')) for _ in range(c.number('I'))]
                require(dims==[('column_index',N,N*N),('row_index',N,N)] and c.number('I')==0 and c.number('I')==N*N,'HT native layout')
                # The first matrix index is contiguous on the CDR wire.
                x=np.frombuffer(c.take(N*N*4),dtype='<f4').reshape((N,N),order='F')
                if k in FLAGS:
                    require(np.all((x==0)|(x==1)),'mask domain');x=x.astype(bool)
                layers[k]=x
            require(c.number('H')==c.number('H')==0 and c.at==len(c.data),'HT data tail')
        else:pack[key]=read_wire(src.read_bytes(),'path' if key=='global_path' else key,ns)[0]
    n=pack['navigation_status'];od=pack['odom'];pose=(*od['xyz'][:2],od['yaw'])
    require(n['version']==v and n['plan_ns']==n['map_ns']==n['stamp_ns']==ns==int(d['ns']) and
        aligned(pose,n['measured_pose']) and dist(od['xyz'],d['base'][:3,3])<1e-8 and not n['prior_cells']
        and pack['actions']=={k:n[k] for k in ('stamp_ns','version','plan_ns','word','ok')}
        and bool(pack['global_path'])==bool(pack['path'])==n['ok']==(v==198)
        and len(pack['path'])==n['path_poses'] and n['status']==row['state'],'raw CDR stamps and motion state')
    anchor=tuple(map(int,d['anchor']))
    require(dist((anchor[0]*S,anchor[1]*S),(cx,cy))<1e-10 and max(anchor)<0,'world anchor')
    direct=d['direct'];wall=np.isfinite(d['wall']);same_crop=np.s_[25:-25,25:-25];inp=d['input']
    require(inp.shape==(291,291) and inp.dtype==np.float32 and np.isfinite(inp).all()
        and h(inp)==read(D/'preflight.json')['independent_input_sha'][str(v)] and not (wall&direct).any()
        and same(inp[wall],d['wall'][wall]) and same(inp[direct],d['ground'][direct]) and same(d['valid'],layers['v'])
        and same(direct[same_crop],layers['me']) and same(layers['me'],layers['ph']) and
        same(layers['h'],d['elevation'][same_crop]),'actual input and CDR grid')
    mask=layers['v']&layers['ph']&~layers['ob']
    native=np.stack([layers[f's{k}'] for k in range(8)])
    require(np.array_equal(np.isfinite(native),np.broadcast_to(mask,native.shape)) and np.isnan(native[:,~mask]).all(),'original mask')
    return n,pose,[(x,y,a) for x,y,_,a in pack['path']],anchor,layers,native,mask,d

def touched(a,b):
    # Direct line-vs-closed-pixel interval test, independent of the production template.
    x,y=a[0]/S,a[1]/S;u,v=b[0]/S,b[1]/S
    for i in range(floor(min(x,u))-1,ceil(max(x,u))+2):
        for j in range(floor(min(y,v))-1,ceil(max(y,v))+2):
            lo,hi=0.,1.
            for k,p,q in ((i,x,u),(j,y,v)):
                if abs(q-p)<1e-12:
                    if abs(p-k)>.50000000001:hi=-1
                else:
                    r,s=sorted(((k-.5-p)/(q-p),(k+.5-p)/(q-p)))
                    lo=max(lo,r);hi=min(hi,s)
            if lo<=hi+1e-10:yield i,j

def route(m,n,p):
    require(len(p)==46==len(n['word'])+1 and n['ingress']=='+F+' and n['status']=='verified'
        and aligned(p[0],n['measured_pose']) and aligned(p[-1],n['target']),'published route')
    body=set();owners=defaultdict(list)
    for i,(a,b,cmd) in enumerate(zip(p[:-1],p[1:],n['word'],strict=True),1):
        length=dist(a[:2],b[:2]);turn=remainder(b[2]-a[2],tau)
        motion=(length if cmd=='F' else -length,0.) if cmd in 'FR' else (0.,turn)
        require(aligned(m.advance((*a,0),motion),b) and m.name(motion)==cmd,'command from original Path')
        if i<=len(n['ingress']):hit,refs=m.geometry((0.,0.),(*a,0),motion)
        else:
            x,y=round(a[0]/S),round(a[1]/S);k=next(k for k,angle in enumerate(m.T.TH) if aligned((x*S,y*S,angle),a))
            xx,yy,h2=m.T.step((x,y,k),cmd)
            require(aligned((xx*S,yy*S,m.T.TH[h2]),b),'primitive endpoint')
            footprint,samples,_=m.template(k,cmd)
            hit={(x+dx,y+dy) for dx,dy in footprint}
            refs={(x+dx,y+dy,ch,z) for dx,dy,ch,z in samples}
        start=a[2];end=start+turn
        lo,hi=sorted((start,end))
        bins={k%8 for k in range(floor(lo*4/pi+.5),floor(hi*4/pi+.5)+1)}
        gates={(x+OFF[k][0],y+OFF[k][1],k,50 if cmd in 'FR' else 65) for x,y in touched(a,b) for k in bins}
        require(gates==refs,'independent gate geometry differs at action '+str(i))
        body.update(hit)
        for key in gates:owners[key].append(i)
    require(len(body)==n['swept_support_cells']==n['swept_measured_cells']==2061 and len(owners)==n['directional_gates']==116,'gate/sweep denominator')
    return sorted(owners),owners,body

def transform(phase,x,y):
    # Signed world displacements, never unsigned array addresses.
    return [(x,y),(-y,x),(-x,-y),(y,-x)][phase]
def windows(mask):
    # Every output pixel has a complete 51 x 51 window in the recorded input.
    p=np.pad(mask.astype(np.int64).cumsum(0).cumsum(1),((1,0),(1,0)))
    return p[51:,51:]+p[:-51,:-51]-p[51:,:-51]-p[:-51,51:]

def readback(v,anchor,raw,mask,d,gates,body,layers):
    X=d['input'];C=120
    G=np.array(gates,dtype=np.int64);i=C+anchor[0]-G[:,0];j=C+anchor[1]-G[:,1]
    threshold=G[:,3].astype(float)/100
    checked=body|{g[:2] for g in gates}|{(x-OFF[k][0],y-OFF[k][1]) for x,y,k,z in gates}
    sx,sy=np.array(sorted(checked),dtype=np.int64).T;si=C+anchor[0]-sx;sj=C+anchor[1]-sy
    require(min(si.min(),sj.min())>=0 and max(si.max(),sj.max())<241 and d['direct'][si+25,sj+25].all()
            and mask[i,j].all(),'same original support and score denominator')
    I,J=np.indices(mask.shape,dtype=np.int64);dx,dy=C-I,C-J
    direct=d['direct'];wall=np.isfinite(d['wall']);other=~(direct|wall)
    context=dict(approved=mask,all_direct=windows(direct)==2601,
                 any_wall=windows(wall)>0,any_nearest=windows(other)>0)
    origin=dict(direct=direct,wall=wall,nearest=other)
    meta=dict(input_types={k:int(t.sum()) for k,t in origin.items()},
        masks={k:dict(cells=int((mask&t).sum()),keys=int(t[i,j].sum())) for k,t in context.items()},
        support_checked=len(checked),original_map_scores_sha256=h(raw))
    I0,J0=np.indices(X.shape,dtype=np.int64)
    phases=[];vectors=[];raw_samples=[];failed=[];zero=None
    for phase in range(5):
        rot=phase%4
        with np.load(RUN/f'{v}_{phase}.npz',allow_pickle=False) as file:
            native=file['rotated'];provided=file['aligned']
        require(native.dtype==np.float32 and native.shape==(8,241,241) and
                np.isfinite(native).all() and 0<=native.min()<=native.max()<=1,'saved model output')
        xx,yy=transform(rot,dx,dy);ri=C-xx;rj=C-yy
        kk=np.array([VECTORS.index(transform(rot,x,y)) for x,y in VECTORS],dtype=np.int64)
        require(np.array_equal(kk,(np.arange(8)+2*rot)%8) and np.unique(ri*241+rj).size==N*N,'discrete phase')
        rotated_mask=np.rot90(mask,rot);rotated_input=np.rot90(X,rot)
        wx,wy=transform(rot,145-I0,145-J0)
        for layer in [X,*origin.values()]:
            require(same(np.rot90(layer,rot)[145-wx,145-wy],layer),'291 input and provenance round trip')
        for layer in [*context.values(),layers['h'],*[layers[k] for k in FLAGS]]:
            require(same(np.rot90(layer,rot)[ri,rj],layer),'241 registration round trip')
        permuted=np.empty_like(raw)
        permuted[kk[:,None,None],ri[None,:,:],rj[None,:,:]]=raw
        require(same(permuted[kk[:,None,None],ri[None,:,:],rj[None,:,:]],raw),'original channel permutation')
        require(same(rotated_mask[ri,rj],mask) and same(rotated_input[ri+25,rj+25],X[25:-25,25:-25])
                and same(np.rot90(rotated_input,-rot),X),'integer image and valid mask')
        a,b=ri[i,j],rj[i,j];ch=kk[G[:,2]]
        for u,t,ru,rt in zip(i,j,a,b,strict=True):
            require(same(np.rot90(X[u:u+51,t:t+51],rot),rotated_input[ru:ru+51,rt:rt+51]),'window registration')
        full=native[kk[:,None,None],ri[None,:,:],rj[None,:,:]]
        values=native[ch,a,b].astype(float)
        require(same(full,provided) and np.array_equal(values,full[G[:,2],i,j]) and rotated_mask[a,b].all(),'aligned check only after raw read')
        if not rot:
            masked=np.where(mask,native,np.float32(np.nan))
            require(same(masked,raw) and (zero is None or same(zero,native)),'raw zero and repeat including invalid values')
            zero=native
        if phase==4:break
        delta=(full[:,mask].astype(float)-raw[:,mask].astype(float))
        bad=np.flatnonzero(values<threshold).tolist();failed.append(set(bad));vectors.append(values)
        raw_samples.append(np.stack([a,b,ch],axis=1).tolist())
        stats={}
        for z in (.50,.65):
            orig=raw[:,mask].astype(float)>=z;turned=full[:,mask].astype(float)>=z
            stats[str(z)]=dict(pass_to_fail=int((orig&~turned).sum()),fail_to_pass=int((~orig&turned).sum()))
        phases.append(dict(degrees=rot*90,input_sha256=h(rotated_input),valid_mask_sha256=h(rotated_mask),
            masks_sha256={k:h(np.rot90(t,rot)) for k,t in context.items()},permutation_sha256=h(permuted),
            all_gate_heads=full[:,i,j].T.tolist(),
            head_mapping=kk.tolist(),output_sha256=h(native),valid_cells=int(mask.sum()),valid_scores=int(mask.sum())*8,
            absolute_difference_median_p95_p99_max=np.quantile(abs(delta),[.5,.95,.99,1]).tolist(),
            full_mask_crossings=stats,passed=len(gates)-len(bad),rejected=len(bad),fail_zero_based_rows=bad,
            minimum_margin=float(np.min(values-threshold)),retained_from_zero=len(failed[0]&set(bad)),
            added_vs_zero=len(set(bad)-failed[0]),lost_vs_zero=len(failed[0]-set(bad))))
    values=np.stack(vectors,axis=1);address=np.array(raw_samples,dtype=np.int64).transpose(1,0,2).tolist()
    return phases,values,address,failed,meta

def extract():
    motion,source=inputs();idx=list(map(json.loads,(ROOT/'frames.jsonl').read_bytes().splitlines()))
    require(len(idx)==667,'source recording length')
    ledger={};score={};maps={};fails={};samples={}
    for v in [198,199]:
        n,pose,path,anchor,layers,raw,mask,d=raw_frame(v,idx[v-1])
        if v==198:gates,owners,body=route(motion,n,path);old=path;word=n['word'];target=n['target'];base=pose
        else:require(not path and not n['word'] and n['changes']==dict(rechecked=1,withdrawn=1)
            and n['target']==target and n['status']=='hybrid_budget','v199 old edge and current search')
        a,b,c,f,meta=readback(v,anchor,raw,mask,d,gates,body,layers)
        if v==198:require(abs(a[0]['minimum_margin']-n['gate_margin'])<1e-9,'minimum original direction margin')
        score[v]=b;fails[v]=f;samples[v]=c;maps[v]=layers
        ledger[v]=dict(index=idx[v-1],pose=pose,anchor=anchor,nav_status=n['status'],changes=n['changes'],path_poses=len(path),
            approved_cells=int(mask.sum()),original_motion_prior_cells=n['prior_cells'],phases=a,**meta,
            union_failed_nonzero=sorted(set.union(*f[1:])),always_failed=sorted(set.intersection(*f)))
    records=[]
    for j,(x,y,k,z) in enumerate(gates):
        records.append(dict(key=[x,y,k,z],world_m=[x*S,y*S],direction_deg=k*45,threshold=z/100,
            centre=[x-OFF[k][0],y-OFF[k][1]],actions_one_based=owners[x,y,k,z],
            values={v:score[v][j].tolist() for v in score},native_ijk={v:samples[v][j] for v in score}))
    delta=[]
    for phase in range(4):
        lost=fails[199][phase]-fails[198][phase];recovered=fails[198][phase]-fails[199][phase]
        delta.append(dict(degrees=phase*90,passed_then_failed=sorted(lost),failed_then_passed=sorted(recovered),
            original_30_retained=len(lost&fails[199][0]),original_30_lost=len(fails[199][0]-lost),
            new_vs_original=len(lost-fails[199][0]),failed_both=sorted(fails[198][phase]&fails[199][phase])))
    return dict(source=source,times=ledger,keys=records,body=sorted(body),path=old,word=word,target=target,
        path_m=fsum(dist(a[:2],b[:2]) for a,b in zip(old,old[1:])),
        poses_distance_m=dist(base[:2],pose[:2]),stamp_delta_s=(idx[198]['ns']-idx[197]['ns'])*1e-9,
        gate_types=dict(Counter(k[3] for k in gates)),transitions=delta),maps

def crosscheck(r):
    # No external score or address table is used to construct r.
    context=ROOT.parent/'audit86.1Bg4co6u/context.json'
    refs={context:'d14808b0cb2fe5ff47f70a886fdf6047f9b65f5232cd008d984f9889c33f22f2',
        D/'basis.json':r['source']['trial']['baseline_sha'],
        RUN/'scores.json':'bdbb8044ae0e60e95a06477d0851c5b1d2a72b8d7c80ceb3c0c106d1b30466d2'}
    for p,ref in refs.items():require(digest(p)==ref,'cross-check source '+uid(p))
    base=read(D/'basis.json');scores=read(RUN/'scores.json')
    old=read(context)['rows'];by={tuple(row['gate']):row for row in old}
    keys=[t['key'] for t in r['keys']]
    require(len(by)==len(old)==116 and keys==base['keys']==scores['keys_zero_based']
        and r['word']==base['word'] and base['body']==len(r['body'])
        and np.allclose(r['path'],base['poses'],atol=1e-14,rtol=0),'raw sources vs earlier ledger')
    for j,cmd in enumerate(r['word'],1):
        owned=[z['key'] for z in r['keys'] if j in z['actions_one_based']]
        require(base['parts'][j-1]==dict(cmd=cmd,index=j,keys=owned),'action membership')
    for v,row in r['times'].items():
        ref=base['versions'][str(v)];field='initial' if v==198 else 'later'
        require(all(by[tuple(z['key'])][field]==z['values'][v][0] for z in r['keys']),'original observations')
        require(row['index']==ref['index'] and list(row['anchor'])==ref['anchor'] and row['approved_cells']==ref['approved']
            and row['masks']==ref['masks'] and row['input_types']==ref['input_types'] and row['support_checked']==base['support']
            and row['original_map_scores_sha256']==ref['score_sha'] and
            row['phases'][0]['all_gate_heads']==ref['gate_scores_with_all_heads'],'support or raw score discrepancy')
        for j,a in enumerate(row['phases']):
            b=ref['phase'][str(j)]
            require(a['input_sha256']==b['input_sha'] and a['masks_sha256']==b['mask_sha']
                and a['permutation_sha256']==b['permutation_sha']
                and [t['native_ijk'][v][j] for t in r['keys']]==b['key_ijk'],'address or mask mismatch')
            peer=scores['frames'][str(v)]['phases'][str(j)]
            q=peer['route'];w=peer['all']
            require(a['all_gate_heads']==q['all_heads'] and q['scores']==[t['values'][v][j] for t in r['keys']]
                and q['failed_ids']==a['fail_zero_based_rows'] and (not a['rejected'])==q['phase_pass']
                and q['min_margin']==a['minimum_margin'],'route or head mismatch')
            require(w['n']==a['valid_scores'] and np.allclose(w['abs_p50_p95_p99_max'],
                a['absolute_difference_median_p95_p99_max'],atol=1e-14,rtol=0),'all valid score differences')
            for z,k in a['full_mask_crossings'].items():
                t=w[format(float(z),'.2f')]
                require((k['pass_to_fail'],k['fail_to_pass'])==(t['lost'],t['gained']),'full-map crossings')
    base_set=set(r['transitions'][0]['passed_then_failed'])
    for j,case in enumerate(r['transitions']):
        q=scores['route_time'][str(j)];loss=set(case['passed_then_failed'])
        require(q['dropped']==sorted(loss) and q['kept_from_original_30']==sorted(loss&base_set)
            and q['new_drops']==sorted(loss-base_set) and q['lost_from_original_30']==sorted(base_set-loss),
            'time-vs-phase distinction')
    require(not {'torch','cupy','rclpy'}.intersection(sys.modules),'unexpected live modules')
    r['crosscheck']=dict(references={uid(p):z for p,z in refs.items()},gate_rows=116,
        physical_frames=2,coordinate_choices=4,route_scores_verified=928,
        same_point_eight_channels_verified=7424,raw_zero_and_repeat_bit_exact=True,
        rows_are_zero_based=True,actions_are_one_based=True,all_checks_passed=True)
    return r

def build():
    r,maps=extract()
    crosscheck(r)
    put(OUT/(NAME+'.json'),r)
    for v,row in r['times'].items():
        print(v,'readable',row['approved_cells'],'below threshold',[w['rejected'] for w in row['phases']])
    return r,maps
if __name__=='__main__':build()
