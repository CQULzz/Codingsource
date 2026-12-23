"""Read the third recording's four approved routes and their immediate next maps.

No model, planner, ROS or rendering. All 756 index rows and rotation logs are
checked. Only the six union versions' CDR, context and native nonzero tensors
are opened. Reconstruct the direction gates before opening the peer ledgers.
"""
from collections import Counter,defaultdict
from math import pi,tau,atan2,sin,cos,dist,hypot,remainder,floor,ceil,degrees
from pathlib import Path
import sys,json
import numpy as np
from rotation_read import (WS,OUT,S,N,CDR,FLAGS,OFF,VECTORS,read_wire,aligned,
    digest,require,read,h,same,touched,transform,put,uid)
DATA=Path('/mnt/data/scout_research_20261219')
RAW=DATA/'third86.lvsbl3de';CTX=DATA/'third_detail.6auv8d98/context';ROT=DATA/'cross_ht._g_s6cb0'
D=WS/'evidence/perception/rotation_cross_v1';REF=D.parent/'cross_review_01'
MAIN=D/'cross_ht._g_s6cb0.json';PRE=D/'preflight.json'
PINS={
    D/'PROTOCOL.md':'550aa69a3f85a7e077b2f16cc2b32909cd889a2b7517f3461125f18cd90ff5f4',
    RAW/'sealed.json':'97937ce17fc16202a0cb3d9f649cff52c471afaad2d9096c7da3260846cc7826',
    RAW/'manifest.json':'0c9bb0cd6679d576091ed102e2f9acb22026b6346002d84519ee77ab3b1e719b',
    ROT/'sealed.json':'44c407a2499c118a585239beb08c04d4b1565834fda5013e73f710c1efc2c71a',
    RAW/'frames.jsonl':'403c3bb6dfcc9032a9bb32e6ff591f0768fb4247a1b716713ba9eec4e5540ca1',
    CTX/'frames.jsonl':'3c5419d318e6451dbbbcc4184b40e4f4efd06dbf4036cc95c9629c905bd8156e',
}
PEERS={
    PRE:'ce7df733bd68cbf86e46d95cbe0bcd4653a5cdaa2fd20bdd479ef812813eec50',
    MAIN:'77d820680dc929cb54b859fcb93f1a18aa7b81da4260d57e72b19f79531d3f79',
    REF/'readers.json':'370c314057f0060de30308e3d871f62956bae4a5d3cd6ca9fea22dd2723d3cc1',
    REF/'detail.json':'84227d16d2bab3c9359777956637fd3e1750544cfc95010ae3b36136541c97f8',
}
def lines(p):return list(map(json.loads,p.read_bytes().splitlines()))
def pinned(ds):require(all(digest(p)==v for p,v in ds.items()),'archive or independent evidence changed')
def indexes():
    pinned(PINS)
    sealed=read(RAW/'sealed.json');trial=read(ROT/'sealed.json');manifest=read(RAW/'manifest.json')
    require(trial['passed'] and trial['calls']==3780 and trial['zero_checks']==1512 and
        trial['frames']==sealed['frames']==manifest['frames']==756 and
        all(digest(ROT/f)==sig for f,sig in trial['files'].items()),'trial binding')
    rows=lines(RAW/'frames.jsonl');context=lines(CTX/'frames.jsonl');log=lines(ROT/'frames.jsonl')
    logs={e['frame']:e for e in log}
    require(len(rows)==len(context)==len(log)==len(logs)==756 and
        Counter(r['state'] for r in rows)==sealed['states'],'full index')
    issues=[r['frame'] for r in rows if r['state']=='verified'];priority=sorted(set(issues)|{v+1 for v in issues})
    order=priority+[v for v in range(1,757) if v not in priority]
    require(list(logs)==order and issues==[97,104,105,106],'prioritized union order')
    for v,(r,c) in enumerate(zip(rows,context,strict=True),1):
        z=logs[v];ph=z['transforms']
        require(r['frame']==c['frame']==v and r['ns']==c['ns']==z['ns'] and
            (v==1 or r['ns']>rows[v-2]['ns']) and r['sha256']['ht']==c['source'] and c['matched'] and c['saved']
            and z['approved']==c['approved'] and [t['j'] for t in ph]==list(range(5))
            and ph[0]['output']==ph[4]['output'] and ph[0]['masked']==ph[4]['masked'] and
            all(t['input']==c['content_sha256']['input'] and not t['changed'] and t['equal_unmasked'] for t in (ph[0],ph[4])),
            'frame/time/zero-phase binding '+str(v))
    return issues,priority,{v:(rows[v-1],context[v-1],logs[v]) for v in priority},sealed
def grid(raw,ns,anchor):
    c=CDR(raw,ns)
    s,lx,ly,x,y,z,i,j,k,w=[c.number('d') for _ in range(10)]
    require((s,lx,ly,i,j,k,w)==(S,N*S,N*S,0.,0.,0.,1.) and
        dist((x,y),[q*S for q in anchor])<1e-10,'grid placement')
    keys=[c.string() for _ in range(c.number('I'))]
    require(keys==['h',*FLAGS,*[f's{k}' for k in range(8)]] and
        [c.string() for _ in range(c.number('I'))]==['h'] and c.number('I')==15,'map layers')
    layers={}
    for name in keys:
        dims=[(c.string(),c.number('I'),c.number('I')) for _ in range(c.number('I'))]
        require(dims==[('column_index',N,N*N),('row_index',N,N)] and c.number('I')==0 and c.number('I')==N*N,'grid strides')
        a=np.frombuffer(c.take(N*N*4),dtype='<f4').reshape((N,N),order='F')
        if name in FLAGS:
            require(np.all((a==0)|(a==1)),'binary mask');a=a.astype(bool)
        layers[name]=a
    require(c.number('H')==c.number('H')==0 and c.at==len(c.data),'grid end')
    valid=layers['ph']&layers['v']&~layers['ob']
    scores=np.stack([layers[f's{k}'] for k in range(8)])
    require(np.all(np.isfinite(scores)==valid[None]) and np.isnan(scores[:,~valid]).all(),'published mask')
    return layers,scores,valid
def decode(v,rows):
    r,c,log=rows;ns=r['ns'];anchor=c['anchor'];msgs={};src=RAW/'frames'/f'{v:04}'
    require(set(r['sha256'])=={'ht','odom','actions','navigation_status','path','global_path'},'six raw streams')
    for k,sig in r['sha256'].items():
        p=src/(k+'.cdr');require(digest(p)==sig,'wire binding')
        if k=='ht':layers,raw,valid=grid(p.read_bytes(),ns,anchor)
        else:msgs[k]=read_wire(p.read_bytes(),'path' if k=='global_path' else k,ns)[0]
    n=msgs['navigation_status'];od=msgs['odom'];poses=[[x,y,a] for x,y,_,a in msgs['path']]
    require(ns==n['stamp_ns']==n['map_ns']==n['plan_ns'] and n['version']==v and
        n['status']==r['state'] and not n['prior_cells'] and
        msgs['actions']=={k:n[k] for k in ('stamp_ns','version','plan_ns','word','ok')} and
        bool(poses)==bool(msgs['global_path'])==n['ok'] and len(poses)==n['path_poses'] and
        aligned(n['measured_pose'],[*od['xyz'][:2],od['yaw']]) and
        (not poses or (aligned(poses[0],n['measured_pose']) and aligned(poses[-1],n['target']))),'original status')
    src=CTX/f'{v:04}.npz';require(digest(src)==c['file_sha256'],'context data')
    with np.load(src,allow_pickle=False) as f:ctx={k:f[k] for k in f.files}
    x=ctx['input'];origins=[ctx['direct'],ctx['finite_wall'],~(ctx['direct']|ctx['finite_wall'])]
    require(x.shape==(291,291) and x.dtype==np.float32 and np.isfinite(x).all() and
        all(h(ctx[k])==sig for k,sig in c['content_sha256'].items()) and not (origins[0]&origins[1]).any() and
        same(ctx['approved'],valid) and same(ctx['valid'],layers['v']) and
        same(ctx['direct'][25:-25,25:-25],layers['me']) and ctx['anchor'].tolist()==anchor and
        int(ctx['ns'])==ns and int(valid.sum())==c['approved'],'original input registration')
    outputs=[raw];arrays=[];masks=[];heads=[];proof=[]
    for j,record in enumerate(log['transforms'][:4]):
        rot=np.rot90(x,j);mask=np.rot90(valid,j)
        vec=[VECTORS.index(transform(j,*p)) for p in VECTORS]
        require(h(rot)==record['input'] and same(np.rot90(rot,-j),x) and
            vec==[(k+2*j)%8 for k in range(8)],'rotated input or channel permutation')
        if j:
            p=ROT/'scores'/f'{v:04}_{j}.npy';require(digest(p)==record['file_sha'],'tensor binding')
            a=np.load(p,allow_pickle=False)
            require(a.shape==raw.shape and a.dtype==np.float32 and h(a)==record['output']
                and np.isfinite(a).all() and a.min()>=0 and a.max()<=1,'rotated model output')
            outputs.append(a)
        else:require(h(raw)==record['masked'],'CDR vs recorded zero phase')
        arrays.append(rot);masks.append(mask);heads.append(vec)
        proof.append(dict(phase_deg=90*j,input_sha256=h(rot),native_channels=vec,mask_sha256=h(mask),
            raw_output_sha256=record['output'],tensor_sha256=record.get('file_sha')))
    actual={k:n[k] for k in ('version','stamp_ns','status','word','ok','why','changes','measured_pose','gate_margin')}
    return dict(actual=actual,poses=poses,anchor=anchor,layers=layers,outputs=outputs,images=arrays,origins=origins,
        masks=masks,heads=heads,n=n,proof=dict(ns=ns,anchor=anchor,cdr=r['sha256'],context=c['file_sha256'],
        zero_published_sha256=h(raw),phase=proof,actual=actual,scored_cells=int(valid.sum())))
DX,DY=(a.flatten() for a in np.mgrid[-21:22,-21:22])
def swept(a,b):
    # SAT between a closed map square and a conservative chassis rectangle.
    # The four separating axes are map X/Y and body length/width.
    x,y,t=a;u,v,angle=b;d=dist(a[:2],b[:2]);turn=remainder(angle-t,tau);A=.485;B=.37
    def rect(cx,cy,h,aa,bb):
        i,j=round(cx/S)+DX,round(cy/S)+DY
        px,py=i*S-cx,j*S-cy;c,s=cos(h),sin(h);pad=.5*S*(abs(c)+abs(s))+1e-12
        yes=((abs(px)<=aa*abs(c)+bb*abs(s)+.5*S+1e-12)&(abs(py)<=aa*abs(s)+bb*abs(c)+.5*S+1e-12)&
             (abs(px*c+py*s)<=aa+pad)&(abs(-px*s+py*c)<=bb+pad))
        return set(zip(i[yes].tolist(),j[yes].tolist()))
    if abs(turn)<1e-10:return rect(.5*(x+u),.5*(y+v),t,A+.5*d,B)
    n=max(12,ceil(abs(turn)/(atan2(1,2)/12)-1e-12));delta=turn/n
    pad=2*hypot(A,B)*sin(abs(delta)*.25)+1e-12
    hit=rect(x,y,t,A,B)|rect(u,v,angle,A,B)
    for j in range(n):hit.update(rect(x,y,t+(j+.5)*delta,A+pad,B+pad))
    return hit
def geometry(source):
    p=source['poses'];n=source['n'];word=n['word']
    require(len(word)+1==len(p) and n['ok'],'issued route')
    owners=defaultdict(list);parts=[];body=set()
    for i,(a,b,cmd) in enumerate(zip(p[:-1],p[1:],word,strict=True),1):
        da=remainder(b[2]-a[2],tau);d=dist(a[:2],b[:2]);ds=(b[0]-a[0])*cos(a[2])+(b[1]-a[1])*sin(a[2])
        require((cmd in 'FR' and abs(da)<1e-9 and abs(abs(ds)-d)<1e-9 and
             ((cmd=='F' and ds>0) or (cmd=='R' and ds<0))) or
            (cmd in '+-' and d<1e-9 and ((cmd=='+' and da>0) or (cmd=='-' and da<0))),'original command geometry')
        lo,hi=sorted((a[2],a[2]+da))
        bins={k%8 for k in range(floor(lo*4/pi+.5),floor(hi*4/pi+.5)+1)}
        gates={(x+OFF[k][0],y+OFF[k][1],k,50 if cmd in 'FR' else 65) for x,y in touched(a,b) for k in bins}
        for key in gates:owners[key].append(i)
        hit=swept(a,b);body.update(hit)
        parts.append(dict(step=i,action=cmd,turn_deg=degrees(da),start_pose=a,end_pose=b,body=hit))
    require(len(owners)==n['directional_gates']==n['scored_gates'] and len(body)==n['swept_measured_cells']==n['swept_support_cells'],
        f"source {n['version']} geometry, {len(owners)} / {len(body)} expected {n['directional_gates']} / {n['swept_measured_cells']}")
    return sorted(owners),owners,parts,body

def ij(f,x,y):return (120+f['anchor'][0]-x,120+f['anchor'][1]-y)
def traits(f,x,y):
    u=ij(f,x,y)
    return {tag:bool(f['layers'][tag][u]) for tag in FLAGS}
def support(f,cells):
    p=np.array(sorted(cells),dtype=np.int64)
    i,j=(120+np.array(f['anchor'],dtype=np.int64)-p).T
    require(min(i.min(),j.min())>=0 and max(i.max(),j.max())<241,'support exceeds original crop')
    a=f['layers']
    miss=~a['me'][i,j];obs=a['ob'][i,j];hard=a['hard'][i,j];fresh=a['fresh'][i,j]
    details=dict(total=len(cells),outside=0,unobserved=int(miss.sum()),obstacle=int(obs.sum()),
        hard=int(hard.sum()),fresh=int(fresh.sum()))
    return details,p[miss].tolist(),p[obs].tolist(),p[hard].tolist()
def mapped(f,key):
    x,y,k,z=key;u,v=ij(f,x,y);a,b=f['anchor'];d=x-a,y-b
    require(0<=min(u,v) and max(u,v)<N and f['masks'][0][u,v],'missing reader')
    native=[];scores=[];heads=[];window=[]
    origins=f['origins']
    crop=lambda m,i,j:m[i:i+51,j:j+51]
    for phase in range(4):
        rot=transform(phase,*d);i=120-rot[0];j=120-rot[1];hk=f['heads'][phase]
        # Independently invert row/column index and oriented vector.
        ii,jj=u,v
        for _ in range(phase):ii,jj=240-jj,ii
        require((i,j)==(ii,jj) and f['masks'][phase][i,j] and
            all(same(crop(np.rot90(layer,phase),i,j),np.rot90(crop(layer,u,v),phase)) for layer in origins),
            'orientation or context registration')
        w=crop(f['images'][phase],i,j)
        require(same(w,np.rot90(crop(f['images'][0],u,v),phase)),'rotated support window')
        window.append(h(w))
        values=f['outputs'][phase][hk,i,j]
        require(np.isfinite(values).all(),'unscored native gate')
        scores.append(float(values[k]));heads.append(values.tolist());native.append([i,j,hk[k]])
    return dict(key=list(key),scores=scores,heads=heads,native_ijk=native,window_sha256=window,
        window_counts=[int(crop(layer,u,v).sum()) for layer in origins])
def sample_page(issued,v,geo,f,source):
    keys,owners,parts,body=geo
    pts=body|{t[:2] for t in keys}|{(x-OFF[k][0],y-OFF[k][1]) for x,y,k,z in keys}
    bodycounts,_,_,_=support(f,body)
    full,missing,denied,hard=support(f,pts)
    if v==issued:require(not (missing or denied or hard),'original support')
    failures=[[] for _ in range(4)];records=[];adverse=[]
    for j,key in enumerate(keys):
        item=mapped(f,key);x,y,k,z=key;front=[x,y];centre=[x-OFF[k][0],y-OFF[k][1]]
        steps=[dict(step=i,word=parts[i-1]['action']) for i in owners[key]]
        item.update(index=j,steps=steps,centre=centre)
        item['margin']=[q-z/100 for q in item['scores']]
        for index,m in enumerate(item['margin']):
            if m<0:failures[index].append(j)
        if min(item['margin'])<0<=max(item['margin']):
            item['read']=traits(f,*front);item['centre_info']=traits(f,*centre)
            item['step_bodies']=[support(f,parts[t['step']-1]['body'])[0] for t in steps]
            if issued==v:
                require(len(steps)==1 and k==4 and z==65 and all(t['me'] and not (t['fresh'] or t['ob'] or t['hard'])
                    for t in [item['read'],item['centre_info']]),'issued change type and flags')
                part=parts[steps[0]['step']-1]
                require(part['action'] in '+-' and dist(part['start_pose'][:2],part['end_pose'][:2])<1e-10,'not a pivot')
                adverse.append(dict(issued=v,world_m=[x*S,y*S],centre_m=[c*S for c in centre],
                    **{k:p for k,p in part.items() if k!='body'},**{k:p for k,p in item.items() if k not in ['steps','heads']},
                    action_body=item['step_bodies'][0],original_threshold=.65))
        records.append(item)
    page=dict(frame=v,actual=f['actual'],anchor=f['anchor'],failed_count=list(map(len,failures)),failed_ids=failures,
        lower_margins=[min(k['margin'][i] for k in records) for i in range(4)],fixed_body=bodycounts,
        fixed_support=full,missing_xy=missing,obstacle_xy=denied,hard_xy=hard,
        start_to_observed_xy_m=dist(source['poses'][0][:2],f['actual']['measured_pose'][:2]),
        keys=records)
    return page,adverse

def peers(routes,frames,changed):
    pinned(PEERS)
    pre=read(PRE);main=read(MAIN);peer=read(REF/'readers.json');detail=read(REF/'detail.json')
    require(peer['seal']==main['seal']==PINS[ROT/'sealed.json'] and
        peer['preflight']==main['preflight']==PEERS[PRE] and pre['original_sha']==PINS[RAW/'frames.jsonl'] and
        pre['capture_sha']==PINS[CTX/'frames.jsonl'] and main['changed_at_issue']==sorted({c['issued'] for c in changed}),
        'peer source')
    for v,f in frames.items():
        w=pre['views'][v-1]
        require(w['input_sha']==h(f['images'][0]) and w['all']==int(f['masks'][0].sum()) and
            w['original_sha']==h(f['outputs'][0]),'preflight tensor')
    for i,(p,b,t) in enumerate(zip(routes,pre['plans'],main['routes'],strict=True)):
        require(p['issued']==b['issued']==t['issued'] and p['word']==b['word']==t['word'] and
            np.allclose(p['path'],b['poses'],atol=1e-12,rtol=0) and p['keys']==b['keys']==t['keys'],'path or keys')
        for j,(q,view) in enumerate(zip(p['views'],t['views'],strict=True)):
            ref=peer['rows'][2*i+j];tab=detail['pages'][2*i+j]
            require(q['frame']==view['frame']==ref['n']==tab['frame'] and p['issued']==ref['source']==tab['issued']
                and q['failed_count']==tab['failed_count'] and q['actual']==tab['actual']
                and q['fixed_body']==view['body']==tab['fixed_body'] and q['fixed_support']==view['support']
                and all(q[k]==tab[k] for k in ('anchor','missing_xy','obstacle_xy','hard_xy'))
                and q['failed_ids']==ref['lost'] and q['lower_margins']==ref['lowest'],'support or state')
            for k,u in zip(q['keys'],ref['keys'],strict=True):
                require(all(k[name]==u[name] for name in ('key','index','steps','scores','heads','margin')),'eight-channel mismatch')
            for ix,phase in enumerate(view['phases']):
                require(phase['scores']==[a['scores'][ix] for a in q['keys']] and phase['failed']==q['failed_ids'][ix]
                    and not phase['missing'] and phase['min_margin']==q['lower_margins'][ix],'phase rejection')
            require(ref['changed']==[c['index'] for c in tab['changes']],'changed IDs')
            for change in tab['changes']:
                k=q['keys'][change['index']]
                require(all(k[x]==change[x] for x in ('key','read','centre','centre_info'))
                    and k['window_counts']==change['direct_wall_other']
                    and k['native_ijk']==[a['ijk'] for a in change['phase']]
                    and k['window_sha256']==[a['window'] for a in change['phase']]
                    and k['step_bodies']==[a['body'] for a in change['steps']],'per-step / per-window binding')
            # Retain an exact digest of the independent 8 x 4 reads and enough
            # point-level information to regenerate the figure from this JSON.
            q['eight_head_table_sha256']=h(np.array([k['heads'] for k in q['keys']],dtype='<f4'))
            for k in q['keys']:
                k.pop('heads');k.pop('window_sha256')
def run():
    issues,versions,idx,seal=indexes()
    frames={v:decode(v,idx[v]) for v in versions}
    routes=[];changed=[];count=Counter();uniq=set()
    for v in issues:
        f=frames[v];geo=geometry(f);keys=geo[0]
        route=dict(issued=v,word=f['n']['word'],path=f['poses'],keys=list(map(list,keys)),views=[])
        for t in (v,v+1):
            q,w=sample_page(v,t,geo,frames[t],f)
            route['views'].append(q);changed.extend(w)
        count.update(t[3] for t in keys);uniq.update(keys);routes.append(route)
    changed.sort(key=lambda k:k['key'][:2])
    require(count=={50:260,65:38} and len(uniq)==218 and len(changed)==4 and
        [a['key'] for a in changed]==[[x,5,4,65] for x in range(-85,-81)] and
        all(not q['views'][0]['failed_ids'][0] for q in routes),'issue denominator')
    peers(routes,frames,changed)
    require(not {'torch','cupy','rclpy'}.intersection(sys.modules),'unexpected live import')
    result=dict(routes=routes,changed=changed,phase_degrees=[0,90,180,270],cell_m=.04,
        frames={v:f['proof'] for v,f in frames.items()},sources={uid(k):v for k,v in {**PINS,**PEERS}.items()},
        scope=seal['scope'],recording_frames=756,issued_versions=issues,index_rows_checked=756,
        decoded_versions=versions,original_cdr_checked=36,rotated_output_files_checked=18,
        gate_read_occurrences=596,aligned_direction_scores=2384,aligned_eight_head_scores=19072,
        issued_gates=298,unique_gates=len(uniq),translation_gates=count[50],pivot_gates=count[65],
        changed_pivots=len(changed),changed_translations=0,all_checks_passed=True)
    put(OUT/'third_rotation.json',result)
    for route in routes:print(route['issued'],[(q['frame'],q['failed_count'],q['actual']['status'],len(q['missing_xy'])) for q in route['views']])
    print([(t['issued'],t['step'],t['key'],t['scores']) for t in changed])
if __name__=='__main__':run()
