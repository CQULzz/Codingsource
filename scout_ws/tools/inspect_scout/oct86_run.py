"""Read the six original topics and independent acknowledgements. No ROS or search."""
from collections import Counter,defaultdict
from pathlib import Path
from hashlib import sha256
from math import dist,fsum,remainder,tau
import sys,json
import numpy as np
from draw import OUT,WS,require
from garage_hits import CDR
from door_run import aligned,digest
from indoor391_map import read_wire
from tunnel193_run import write

ROOT=Path('/mnt/data/scout_research_20261219/oct86.dnbiagm2')
REF=WS/'evidence/perception/october_resume.bPRqj6uf'
FLAGS=['ph','me','v','ob','hard','fresh']
KEYS=['h',*FLAGS,*['s'+str(i) for i in range(8)]]
CELL=(27,-73)
GOAL=[.96,-2.88,-.4636476090008061]
HASHES={}


def read(p):
    HASHES[str(p.relative_to(WS) if p.is_relative_to(WS) else p)]=digest(p)
    with p.open('rb') as f:return [json.loads(s) for s in f] if p.suffix=='.jsonl' else json.load(f)


def geometry(man):
    for k in ('motion.py','lattice.py','roadmap.py','terrain.py'):
        f='src/scout_navigation/scout_navigation/'+k
        require(man['source_sha256'][f]==digest(WS/f)==
            digest(Path(man['installed_runtime']['scout_navigation']['root'])/k),'geometry revision')
    sys.path.insert(0,str(WS/'src/scout_navigation'))
    from scout_navigation import motion
    sys.path.pop(0)
    return motion


def grid(blob,ns,report):
    c=CDR(blob,ns)
    s,lx,ly,x,y,z,u,v,w,q=[c.number('d') for _ in range(10)]
    i,j=round(x/.04),round(y/.04)
    require((s,lx,ly,u,v,w,q)==(.04,.04*241,.04*241,0,0,0,1) and [x,y,z]==report['center']
            and dist([x,y],[.04*i,.04*j])<1.e-8,'HT registration')
    require([c.string() for _ in range(c.number('I'))]==KEYS==report['layers'] and
            [c.string() for _ in range(c.number('I'))]==['h'] and c.number('I')==len(KEYS),'HT fields')
    a={}
    for k in KEYS:
        require([(c.string(),c.number('I'),c.number('I')) for _ in range(c.number('I'))]==
                [('column_index',241,241**2),('row_index',241,241)] and c.number('I')==0 and
                c.number('I')==241**2,'HT layout')
        w=np.frombuffer(c.take(241**2*4),dtype='<f4').reshape(241,241).T[::-1,::-1]
        if k in FLAGS:
            require(np.all((w==0)|(w==1)) and w.sum()==report[k],'flag '+k)
            w=w.astype(bool)
        a[k]=w
    valid=a['me']&a['ph']&a['v']&~a['ob']
    require(not (a['fresh']&~a['me']|a['hard']&~a['ob']|a['me']&a['ob']).any() and
            valid.sum()==report['all_eight_valid'] and all(np.array_equal(np.isfinite(a[k]),valid) for k in KEYS[7:])
            and c.number('H')==c.number('H')==0 and c.at==len(c.data),'validity of eight scores')
    return a,(i,j)


def expand(m,r,path):
    pieces=[];reads=set()
    for j,(u,v,letter) in enumerate(zip(path[:-1],path[1:],r['word'],strict=True)):
        if j<len(r['ingress']):
            d=dist(u[:2],v[:2]);turn=remainder(v[2]-u[2],tau)
            action=(-d if letter=='R' else d,turn)
            require(aligned(m.advance((*u,0),action),v) and m.name(action)==letter,'ingress')
            body,keys=m.geometry((0.,0.),(*u,0),action)
        else:
            x,y=round(u[0]/.04),round(u[1]/.04)
            h=next(k for k,t in enumerate(m.T.TH) if aligned([x*.04,y*.04,t],u))
            i,l,h2=m.T.step((x,y,h),letter)
            require(aligned((i*.04,l*.04,m.T.TH[h2]),v),'Path primitive')
            offsets,readers,_=m.template(h,letter)
            body={(x+a,y+b) for a,b in offsets}
            keys={(x+a,y+b,k,z) for a,b,k,z in readers}
        pieces.append(body);reads.update(keys)
    union=set.union(*pieces)
    require(len(union)==r['swept_support_cells'] and len(reads)==r['directional_gates'],'original sweep')
    return union,reads,[j for j,q in enumerate(pieces,1) if CELL in q]


def inspect(m,v,a,c,hard,veto,path,old,r,reference):
    def ix(x,y):
        i,j=x-c[0]+120,y-c[1]+120
        require(0<=i<241 and 0<=j<241,'unavailable off-page evidence')
        return i,j
    direct=a['me']&~veto
    def test(body):
        lost=[q for q in sorted(body) if not direct[ix(*q)]]
        return dict(cells=len(body),direct=len(body)-len(lost),missing=lost)
    def assess(z,ref):
        body,gates,steps=z
        status=test(body)
        samples=[]
        for x,y,k,cut in sorted(gates):
            val=float(a['s'+str(k)][ix(x,y)])
            require(val>=cut/100 and direct[ix(x,y)] and direct[ix(*m.centre((x,y,k,cut)))],'failed gate')
            samples.append([x,y,k,cut,val])
        margin=min(s[4]-s[3]/100 for s in samples)
        require(ref['sweep_cells']==len(body) and ref['gates']==len(gates) and
                abs(ref['minimum_scored_margin']-margin)<1.e-7 and not ref['failed_gates'] and
                ref['admissible']==(v!=23) and status['missing']==([CELL] if v==23 else []),'independent old Path')
        return dict(**status,gate_count=len(gates),margin=margin,reads=samples,steps_covering_cell=steps)
    data={}
    if old is not None:data['previous_route']=assess(old,reference[v-1]['next']['old_geometry'])
    if path:
        old=expand(m,r,path)
        data['current_route']=assess(old,reference[v]['assessment'])
    x,y,h,_=r['grid_root'];si=(x*.04,y*.04,m.T.TH[h])
    for label,z in (('instant_pose',r['measured_pose'][:3]),('root',si),('goal',GOAL)):
        data[label]=test(m.measured_sweep(None,z))
    pos=ix(*CELL)
    data['focus']={k:bool(a[k][pos]) for k in FLAGS}
    data['focus'].update(h_m=float(a['h'][pos]),veto=bool(veto[pos]),hard_history=bool(hard[pos]),
        finite_scores=sum(int(np.isfinite(a[k][pos])) for k in KEYS[7:]),native_ij=[240-pos[0],240-pos[1]])
    data['source_grid_center_cell']=c
    if v==23:
        require(data['instant_pose']['direct']==data['instant_pose']['cells']==489 and
            data['root']['direct']==data['root']['cells']==475 and data['goal']==dict(cells=513,direct=512,missing=[CELL])
            and r['why']==['obstacle',list(CELL)] and r['changes']['withdrawn']==1 and
            not any(r['stats'].values()) and not hard[pos] and a['ob'][pos] and not a['me'][pos] and
            not any(tuple(k[:2])==CELL for k in old[1]),'endpoint support vs prior Path')
    # Retain the same world crop, y descending. The first two classes separate unknown and veto.
    # 0 unknown, 1 currently effective support, 2 current veto, 3 historical veto, 4 hard.
    ext=(-22,45,-96,-43)
    l,b=ix(ext[0],ext[2]);u,t=ix(ext[1],ext[3])
    raster=np.select([hard,a['ob'],veto,direct],[4,2,3,1],default=0)[l:u+1,b:t+1].T[::-1]
    data.update(bounds_cells=ext,rows=[''.join(map(str,z)) for z in raster])
    if v in (22,23):
        data['sweep']=[list(q) for q in sorted(old[0])]
        data['goal_cells']=[list(q) for q in sorted(m.measured_sweep(None,GOAL))]
    return data,old


def run():
    seal=read(ROOT/'sealed.json');man=read(ROOT/'manifest.json');summary=read(ROOT/'summary.json')
    index=read(ROOT/'frames.jsonl');timing=read(ROOT/'timings.jsonl');receipts=read(ROOT/'receipts.json')
    auth=read(REF/'oct86_authorization.json');visual=read(REF/'oct86_visual_manifest.json')
    inp=read(WS/man['inputs']);reports=defaultdict(dict)
    for msg in read(ROOT/'replay.jsonl'):
        q=msg.get('result',msg)
        if 'stamp_ns' in q:reports[q['stamp_ns']][msg['topic']]=q
    require(len(index)==len(timing)==summary['same_stamp_ack']==man['frames']==358 and
            all(digest(ROOT/k)==z for k,z in seal['sha256'].items()) and
            auth['index_sha256']==seal['sha256']['frames.jsonl'] and auth['primary_sha256']==seal['sha256']['replay.jsonl']
            and digest(WS/man['inputs'])==man['input_sha256'] and man['profile']['sync_nav'] and
            not man['profile']['sim_prior'] and not man['control'] and seal['lock_version']==20 and
            seal['locked_goal']==GOAL and not summary['additional_plans'] and not summary['goal_inputs'],'frozen run')
    m=geometry(man);ref={q['frame']:q for q in auth['authorized']};old=None
    o=500;veto=np.zeros((1001,1001),bool);hard=np.zeros_like(veto);seen=np.zeros_like(veto)
    frames=[];plan=[];states=Counter()
    for v,(idx,clock,head,source) in enumerate(zip(index,timing,inp['cloud_headers'],inp['paired'],strict=True),1):
        ns=idx['ns'];q=reports[ns];z=ROOT/'frames'/f'{v:04}';raw={}
        for key,sha in idx['sha256'].items():
            raw[key]=(z/(key+'.cdr')).read_bytes()
            require(sha256(raw[key]).hexdigest()==sha,'CDR hash')
        require(sorted(raw)==man['raw_topics'] and ns==head[0]==source['ns']==clock['ns'] and
                source['bracket'][0]<=ns<=source['bracket'][1] and v==clock['frame']==idx['frame']==source['index'],'source stamps')
        a,c=grid(raw['ht'],ns,q['ht']);cx,cy=c
        require(max(abs(cx),abs(cy))<=o-120,'grid range')
        sl=np.s_[o+cx-120:o+cx+121,o+cy-120:o+cy+121]
        hard[sl]|=a['hard'];veto[sl]&=~a['fresh'];veto[sl]|=a['ob']|hard[sl];seen[sl]|=a['me']
        r,text=read_wire(raw['navigation_status'],'navigation_status',ns)
        action=read_wire(raw['actions'],'actions',ns)[0]
        od=read_wire(raw['odom'],'odom',ns)[0];pose=[*od['xyz'][:2],od['yaw']]
        paths=[[[x,y,h] for x,y,_,h in read_wire(raw[k],'path',ns)[0]] for k in ('path','global_path')]
        path,glob=paths;ok=r['ok'];states[r['status']]+=1
        require(r==q['navigation_status'] and v==r['version'] and ns==r['plan_ns']==r['map_ns']==r['stamp_ns'] and
                aligned(pose,r['measured_pose']) and dist(od['xyz'],source['base_xyz'])<1e-7 and
                action=={k:r[k] for k in ('stamp_ns','plan_ns','version','ok','word')} and r['prior_cells']==0 and
                not r['prior_checks'] and r['execution']=='idle' and ok==bool(path)==bool(glob)==bool(r['word'])==(20<=v<=22)
                and r['status']==idx['state'] and len(path)==r['path_poses'] and
                abs(fsum(dist(x[:2],y[:2]) for x,y in zip(path,path[1:]))-r['path_m'])<5.1e-6 and
                int(seen.sum())==r['measured_cells'] and (v<20 or r['target']==GOAL),f'v{v} odom / Path / HT / ack')
        if ok:require(aligned(path[0],pose) and aligned(path[-1],GOAL) and len(glob)==2 and
                      aligned(glob[0],path[len(r['ingress'])]) and aligned(glob[-1],GOAL),'local vs global')
        ack={}
        for k in receipts:
            file=ROOT/k/f'{v:04}.json'
            packet=json.loads(file.read_bytes())
            require(digest(file)==receipts[k][v-1] and packet['frame']==v and packet['ns']==ns,'receipt')
            ack[k]=packet
        pr=ack['producer'];co=ack['consumer'];ms=clock['ms']
        require(pr['status_sha256']==sha256(json.dumps(r,sort_keys=True,separators=(',',':')).encode()).hexdigest()==idx['status_sha256'] and
                pr['input_sha256']==source['payload_sha256'] and co['consumed']==idx['consumed'] and
                co['status']==r['status'] and co['word']==r['word'] and co['authorized']==ok and
                pr['release_ns']<co['paired_ns']<=co['decision_ns']<pr['ack_ns']<=idx['archived_ns']<=ack['released']['ready_ns']
                and abs((pr['ack_ns']-pr['release_ns'])/1e6-ms['release_to_ack'])<1e-6 and
                abs((co['decision_ns']-pr['release_ns'])/1e6-ms['release_to_decision'])<1e-6,f'v{v} receipt time')
        f=dict(v=v,ns=ns,t_s=(ns-man['first_ns'])/1e9,pose=pose,state=r['status'],word=r['word'],path=path,
               path_m=r['path_m'],path_poses=len(path),grid_root=r['grid_root'],global_path=glob,why=r['why'],
               changes=r['changes'],stats=r['stats'],measured_cells=r['measured_cells'],ack_ms=ms['release_to_ack'],
               decision_ms=ms['release_to_decision'])
        if 20<=v<=23:
            f['audit'],old=inspect(m,v,a,c,hard[sl],veto[sl],path,old,r,ref)
            plan.append(v)
        frames.append(f)
    require(states==auth['states']==summary['states']==seal['states'] and len(frames)*6==seal['raw_cdr'] and
            all(index[e['frame']-1]['sha256']==e['cdr_sha256'] for e in visual['frames']),'final states')
    delta=np.diff([f['ns'] for f in frames])/1e6
    dur=[f['ack_ms'] for f in frames];stats=np.percentile(dur,[0,50,95,100]).tolist()
    require(min(dur)>max(delta) and np.allclose(stats,seal['timing_ms_min_median_p95_max']['release_to_ack']),'timings')
    result=dict(source=str(ROOT),seal_sha256=digest(ROOT/'sealed.json'),source_sha256=HASHES,
          bag=man['bag'],origin=inp['origin'],clock=man['clock'],goal=GOAL,states=states,lock_v=20,
          recorded_xy_m=fsum(dist(x['pose'][:2],y['pose'][:2]) for x,y in zip(frames,frames[1:])),
          scan_step_min_median_max_ms=np.percentile(delta,[0,50,100]).tolist(),
          release_ack_min_median_p95_max_ms=stats,raw_cdr=seal['raw_cdr'],scope=seal['scope'],
          grid_codes=['unknown','direct','current veto','previous veto','hard now or history'],frames=frames)
    print(states,stats,result['recorded_xy_m'],[f['audit']['focus'] for f in frames[19:23]],flush=True)
    write(OUT/'oct86_replay.json',result)


if __name__=='__main__':run()
