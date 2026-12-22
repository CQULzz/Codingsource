"""Single accepted rolling arm only. Offline readback, no search, inference or execution."""
from pathlib import Path
from math import dist,fsum
from hashlib import sha256
from collections import defaultdict,Counter
from base64 import b64encode,b64decode
from zipfile import ZipFile
import sys,json,zlib
import numpy as np
from draw import WS,OUT,require
from door_run import aligned,digest
from tunnel120_run import grid,read_cdr,canonical
from indoor391_map import read_wire
from indoor391_heading_run import Mission
from sensor_run import command
HERE=Path(__file__).resolve().parent
X=WS/'evidence/exploration'
APPROVED=X/'relay_child_results/rolling.json'
D=X/'tail_withdrawal_v2'
ROOT=Path('/mnt/data/scout_research_20261219/sim77/tunnel120_relay01/rolling')
NAME='rolling_viewer';HTML=OUT/(NAME+'.html');AUDIT=OUT/(NAME+'_audit.json');STAGE=OUT/'.rolling-stage'
S=.04;TICK=100000000;N=1201
PIN='f6bb90a8e2fe0139707948a8c407279c2d1ef7db8dfb6a2564c08de263adc78f'
BOUNDS=(-308,141,-97,57)
GATES=((-107,-24),(-103,0))
PINS={}
def pin(p):
    k=str(p.relative_to(WS) if p.is_relative_to(WS) else p)
    if k not in PINS:PINS[k]=digest(p)
    return PINS[k]
def read(p):
    pin(p);return json.loads(p.read_bytes()) if p.suffix!='.jsonl' else list(map(json.loads,p.read_bytes().splitlines()))
def serialize(a):return json.dumps(a,ensure_ascii=False,allow_nan=False,separators=(',',':')).replace('<','\\u003c')
def fmt(z):return json.dumps(z,ensure_ascii=False,allow_nan=False,indent=1)+'\n'
def geometry(sig):
    d=X/'relay_v1/flight';manifest=d/'sources.sha256'
    require(pin(manifest)==sig,'frozen source manifest')
    index={k:h for h,k in (s.split(None,1) for s in manifest.read_text().splitlines())}
    for file in ('motion.py','lattice.py'):
        f='src/scout_navigation/scout_navigation/'+file
        require(index[f]==pin(d/'build_frozen'/f),'motion geometry')
    sys.path.insert(0,str(d/'build_frozen/src/scout_navigation'))
    from scout_navigation import motion
    sys.path.pop(0)
    require(Path(motion.__file__).resolve()==(d/'build_frozen/src/scout_navigation/scout_navigation/motion.py').resolve(),'wrong source')
    return motion
def map_bytes(m):
    l,r,b,t=BOUNDS;o=m.o
    sl=np.s_[l+o:r+o+1,b+o:t+o+1]
    direct=m.direct[sl];scored=np.isfinite(m.scores[0][sl])
    raster=np.select((m.veto[sl],direct&scored,direct,m.me[sl]),(3,1,2,4),0).astype('u1')
    return raster.T[::-1].copy().tobytes()
def raw_gate(m,a,c,q,v,past):
    x,y=q;i,j=c[0]+120-x,c[1]+120-y
    inside=min(i,j)>=0 and max(i,j)<241
    raw=None;sc=None
    if inside:
        ij=(240-i,240-j);raw={k:bool(a[k][ij]) for k in ('me','ph','v','ob','fresh','hard','expired')}
        sc=float(a['s4'][ij]) if np.isfinite(a['s4'][ij]) else None
        past['write']=v
        if sc is not None:past.update(last=v,score=sc)
    val=m.val((*q,4,50));ix=m.ix(q)
    if val is not None:past['valid']=v
    require(val==(sc if inside else past.get('cached')),'crop score')
    past['cached']=val
    return dict(inside=inside,ij=[i,j] if inside else None,flags=raw,raw=sc,direct=bool(m.direct[ix]),
        veto=bool(m.veto[ix]),score=val,last=past.get('last'),lastScore=past.get('score'),
        valid=past.get('valid'),write=past.get('write'),edge=c[0]+120)
def expand(motion,root,word):
    u=tuple(root);line=[];full=[];cells=set();keys=defaultdict(list);poses=[]
    for i,c in enumerate(word+'S'):
        x,y,h,g=u;poses.append([x*S,y*S,motion.T.TH[h]]);full.append(list(u))
        body,gates,support=motion.template(h,c)
        cells.update((x+dx,y+dy) for dx,dy in support)
        for dx,dy,k,z in gates:keys[x+dx,y+dy,k,z].append(i)
        if c=='S':break
        u=motion.T.next_state(u,c)
        if c in 'FR':line.append(list(u[:2]))
    return dict(end=list(u),trace=canonical(line),path=poses,grid=full,cells=cells,keys=keys)
def verify(m,z,which,ref,expect):
    cells=z['cells'];keys=z['keys']
    require(canonical(sorted(keys))==ref['gate_sha256'] and canonical(sorted(cells))==ref['support_sha256']
        and len(cells)==ref['support']==ref['direct'] and len(keys)==ref['unique_gate_keys'] and
        all(m.direct[m.ix(q)] for q in cells),which+' body and readers')
    missing=[k for k in keys if m.val(k) is None]
    require(missing==expect and all(m.val(k)>=k[3]/100 for k in keys if k not in missing),'read score')
    if expect:
        require(keys[expect[0]]==ref['exceptions'][0]['atoms'] and ref['pure_missing'] and not ref['support_exceptions'],'tail exception')
    else:require(ref['complete_direct_scored_and_return'] and not ref['first_denials'],'head present, prior return audit')
    return dict(cells=len(cells),readers=len(keys),missing=missing,metres=fsum(dist(u[:2],v[:2]) for u,v in zip(z['path'],z['path'][1:])))
def load():
    require(pin(APPROVED)==PIN,'single-arm signature')
    ok=read(APPROVED);f=ok['frozen_report']
    require(ok['arm']==f['policy']=='rolling' and ok['scored'] and f['primary_eligible'] and not f['problems']
        and f['metrics']['complete'] and f['issued_intervals']==1200 and f['consumer_archive']['matched_receiver_packets']==2402
        and f['observations']['paired_count']==N and f['observer']==dict(matched=N,missing_versions=[])
        and Path(ok['identity']['trial'])/'rolling'==ROOT and ok['sidecars']['rolling']['registered_return_code']==0,'approved')
    for key,p in [('loaded','relay_stdin_01/rolling_loaded.json'),('returned','relay_stdin_01/rolling_returned.json'),('host','foreground_v4/relay_rolling_after.json')]:
        require(pin(WS/'evidence/sim'/p)==ok['sidecars']['rolling'][key+'_sha256'],'signed exit')
    require(pin(D/'rolling.sha256')=='613f9c8eb9658e3a8de1a0483026e1c574a1e2610052db65e36777d726f244e6','diagnostic seal')
    for line in (D/'rolling.sha256').read_text().splitlines():
        h,k=line.split('  ');require(pin(D/k)==h,k)
    evidence=read(D/'rolling_01.json');brief=read(D/'rolling_brief.json');windows=read(D/'rolling_windows.json')
    require(evidence['acceptance_sha256']==PIN==windows['signed_arm_sha256'] and
        evidence['versions']==[502,506] and brief['fork']==evidence['first_control_fork']==506
        and evidence['distinct_intentions']==1,'withdrawal proof')
    ev={q['version']:q for q in evidence['observed_events']}
    motion=geometry(ok['identity']['identity']['sources_manifest_sha256'])
    base=ROOT/'feedback';seal=read(base/'seal.json');terminal=read(base/'terminal.json');track=read(base/'trajectory.jsonl')
    cap=read(ROOT/'capture.json');consumer=f['consumer_archive']['files'];jrn=read(ROOT/'planning_order.jsonl')
    require(f['closure']=={k+'_sha256':pin(base/(k+('.jsonl' if k=='trajectory' else '.json'))) for k in ('seal','closed','trajectory','terminal')}
        and seal['complete'] and seal['files']==cap['files'] and terminal['locked'] and not terminal['motion_issued']
        and len(track)==N==terminal['frames'] and f['run']['release_sha256']==pin(ROOT/'released.json')
        and seal['journal_sha256']==pin(ROOT/'planning_order.jsonl'),'closure')
    for k,h in {**seal['files'],**consumer}.items():require(pin(ROOT/k)==h,'archive hash '+k)
    indices=[read(ROOT/(a+'.json')) for a in ['rejection_cdr','consumer_cdr']]
    wire=read(ROOT/'wire.json');messages=defaultdict(list);published=read(base/'published_feedback.jsonl')
    joins=[r for r in jrn if r['kind']=='join'];issues=[r for r in jrn if r['kind']=='issued']
    require(all(a['complete'] and a['paired_frames']==N for a in indices) and wire['complete'] and
        len(joins)==len(issues)==N and pin(base/'published_feedback.jsonl')==f['wire']['published_feedback_sha256'],'sources')
    for r in wire['messages']:messages[r['stamp_ns']].append(r)
    replay=[];events=[];used=Counter();maps=[];mx={};audit=[];trips={};old=None;last=0
    m=Mission();watch=[{},{}];gating=[];pos=[];distance=0.;last_growth=None;arrivals=[]
    with ZipFile(ROOT/'wire.zip') as wires,ZipFile(ROOT/'consumer_cdr.zip') as client,ZipFile(ROOT/'rejection_cdr.zip') as logger:
        for v,r in enumerate(track,1):
            tick=v*TICK;after=track[v] if v<N else None
            require(tick==r['stamp_ns']==joins[v-1]['ns']==issues[v-1]['ns'] and issues[v-1]['version']==v,'clock')
            rec={};facts=[]
            for e in messages[tick]:
                k=e['topic'].split('/')[-1];raw=read_cdr(wires,e,tick);u,txt=read_wire(raw,k,tick)
                used[k]+=1
                if k=='execution_status':events.append(u);facts.append([u['state'],u['reason']]);continue
                require(k not in rec,'wire duplicate');rec[k]=u
            require(set(rec)=={'actions','path','navigation_status'},'three issued topics')
            n=rec['navigation_status'];a0=rec['actions']
            require(n==(after or terminal)['source_status'] and tick==n['stamp_ns']==n['map_ns']==n['plan_ns']
                and v==n['version'] and a0=={k:n[k] for k in ('stamp_ns','version','plan_ns','ok','word')},'signed issue')
            blobs={}
            for k in ['ht','odom']:
                pk,pk2=[index['frames'][str(tick)]['/scout/'+k] for index in indices]
                require(pk['sha256']==pk2['sha256']==joins[v-1]['hashes'][k],'receiver')
                blobs[k]=read_cdr(logger,pk,tick)
                require(blobs[k]==read_cdr(client,pk2,tick),'consumer byte comparison')
            od=read_wire(blobs['odom'],'odom',tick)[0];pose=[*od['xyz'][:2],od['yaw']]
            require(aligned(pose,r['odom_xyyaw']) and aligned(pose,[r['x'],r['y'],r['yaw']])
                and aligned(pose,n['measured_pose']),'entity and CDR odometry')
            path=[[x,y,h] for x,y,z,h in rec['path']]
            require(n['ok']==bool(path) and len(path)==n['path_poses'] and (not path or
                (len(path)==len(n['word'])+1 and aligned(path[0],pose) and aligned(path[-1],n['target'])))
                and abs(fsum(dist(u[:2],t[:2]) for u,t in zip(path,path[1:]))-n['path_m'])<.000006,'original Path')
            ds=da=None
            if after:
                ds,da=after['signed_m'],after['turn_rad'];c=command(pose,path,1 if len(path)>1 else 0)[1:] if path else (0.,0.)
                require(after['source_version']==v and after['nav_ack_ns']==tick==after['source_plan_ns']
                    and dist(c,[ds,da])<1e-7 and aligned(motion.advance((*pose,0),(ds,da)),after['odom_xyyaw']),'command and result')
            if r['state']=='reached':arrivals.append(v)
            ht,c=grid(blobs['ht'],tick,pose);m.ingest(ht,c)
            measured=int(m.me.sum());delta=measured-last;last=measured
            if delta:last_growth=v
            require(measured==n['measured_cells']==f['observations']['cell_counts'][v-1] and delta>=0
                and int(m.direct.sum())==n['direct'] and int(m.veto.sum())==n['veto'] and
                int(np.isfinite(m.scores[4]).sum())==n['scored'],'frame map counts')
            cells=[raw_gate(m,ht,c,q,v,watch[j]) for j,q in enumerate(GATES)]
            gating.append(cells);pos.append(pose)
            audit.append(dict(v=v,stamp=tick,cell_counts=measured,delta=delta,pose=pose,path=len(path),actual=[ds,da] if after else None,
                state=r['state'],ok=n['ok'],events=facts,ht=indices[0]['frames'][str(tick)]['/scout/ht']['sha256']))
            if v<474:continue
            if v>475:distance+=abs(r['signed_m'])
            if v>=506:require(not n['ok'] and not path and not n['word'] and n['status']=='no_verified_service'
                 and (not after or (ds==da==0.)),'halt without stale plan')
            a=n.get('relay');rev=n.get('relay_revoked')
            if v in [475,502]:
                hp=expand(motion,n['grid_root'],a['head']);tail=expand(motion,a['end'],a['tail'])
                require(a['start_version']==v and hp['end']==a['end'] and tail['end']==a['remote'] and
                    hp['trace']==a['prefix_xy_sha256'] and tail['trace']==a['tail_xy_sha256'] and
                    len(path)==len(hp['path']) and all(aligned(i,j) for i,j in zip(path,hp['path'],strict=True))
                    and a['head']==n['word'] and a['local_gain']==0 and a['ticks']==150 and not a['prior_checks'],'bound prefix and suffix')
                trips[v]=dict(start=v,decision=n['decision_id'],cut=a['end'],remote=a['remote'],tail=tail['path'],
                    tailWord=a['tail'],headWord=a['head'],local=a['local_gain'],remoteGain=a['remote_predicted_count'],
                    gain=a['whole_gain'],ticks=a['ticks'],left=a['left_ticks'],total=a['whole_ticks'],identity=a['intent_key'])
            if a:
                require(a['start_version'] in trips and a['tail']==trips[a['start_version']]['tailWord']
                    and n['relay_revalidated_at']==v and a['mode']=='rolling','same selected trace')
            loss=None
            if rev:
                case=ev[v];p=case['tail']['exceptions'][0];idx=[502,506].index(v)
                oldTrip=trips[rev['start_version']];q=GATES[idx];state=cells[idx];prior=gating[v-2][idx]
                require(rev==case['event'] and case['classification']=='only_unissued_tail_missing' and rev['reason']=='tail_no_score'
                    and not prior['inside'] and prior['score'] is not None and state['inside'] and state['ij']==[0,120-24*idx]
                    and state['direct'] and not state['veto'] and state['score'] is None and state['valid']==v-1
                    and state['last']==[351,347][idx] and state['lastScore']==prior['score']==p['context']['last_raw_score']
                    and state['flags']==dict(me=True,ph=True,v=False,ob=False,hard=False,fresh=False,expired=False),'re-entry flags')
                oldend=oldTrip['cut'];key=(*q,4,50)
                tail=expand(motion,oldend,oldTrip['tailWord'])
                ta=verify(m,tail,'unissued tail',case['tail'],[key])
                priorPath=old['path']
                require(aligned(pose,priorPath[1]) and old['word'][1:]==case['head']['word'],'real previous path trim')
                head=expand(motion,n['grid_root'],case['head']['word'])
                require(len(head['path'])==len(priorPath)-1 and all(aligned(x,y) for x,y in zip(head['path'],priorPath[1:],strict=True))
                    and head['end']==oldend,'remaining prefix provenance')
                hd=verify(m,head,'issued prefix',case['head'],[])
                win=windows['events'][idx];row=win['tail']['rows'][0]
                require(win['version']==v and win['actual_control']==[ds,da] and win['head_valid']
                    and row['key']==list(key) and row['centre_xy']==list(motion.centre(key))
                    and not row['prior'] and row['raw']==state['flags'] and not row['restored_in_next']
                    and row['source']=='entered_with_last_map_score','cross-reference window')
                require(abs(hd['metres']-case['head']['remaining_distance_m'])<1e-7 and
                    hd['readers']==[123,186][idx] and ta['readers']==[186,213][idx],'remaining prefix')
                loss=dict(old=rev['start_version'],head=priorPath[1:],headCheck=hd,tailCheck=ta,
                    headTicks=case['head']['ticks_with_confirm'],gate=idx,atoms=tail['keys'][key],reader=list(q),
                    centre=list(motion.centre(key)),cause=rev['reason'],rawLast=state['last'],prev=prior['score'],
                    toPose=dist(pose[:2],[t*S for t in q]),toCut=dist(oldend[:2],q)*S)
            raster=map_bytes(m);checksum=sha256(raster).hexdigest()
            if checksum not in mx:
                b=b64encode(zlib.compress(raster,6)).decode();require(zlib.decompress(b64decode(b))==raster,'raster')
                mx[checksum]=len(maps);maps.append(dict(data=b,sha256=checksum,crc=zlib.crc32(raster)))
            frame=dict(v=v,time=(v-1)*.1,pose=pose,path=path,word=n['word'],flags=facts,version=n['decision_id'],
                source=a['start_version'] if a else None,state=r['state'],status=n['status'],causes=n['decision_causes'],
                area=measured,delta=delta,centre=c,gates=cells,loss=loss,distance=distance,next=[ds,da] if after else None,
                map=mx[checksum],length=n['path_m'],direct=n['direct'],ingress=[r['signed_m'],r['turn_rad']])
            audit[-1]['map_crc']=maps[frame['map']]['crc'];replay.append(frame);old=frame
            if v%300==0:print('verified',v,flush=True)
    require(events==published and arrivals==f['wire']['arrivals'] and len(events)==3103 and
        len(replay)==728 and used==dict(actions=N,path=N,navigation_status=N,execution_status=3103) and last_growth==307
        and abs(distance-.68)<1e-7 and measured==65072 and all(z['delta']==0 for z in replay)
        and trips[475]['identity']==trips[502]['identity'] and [x['v'] for x in replay if x['loss']]==[502,506],'final event tally')
    require(all(gating[v-1][i]['score'] is None for i,v in enumerate((503,507))) and
        all(not z['next'] or z['next']==[0.,0.] for z in replay if z['v']>=506),'no stale action')
    rel=f['relay']['selections'];require(len(rel)==2 and [q['actual_intervals'] for q in rel]==[27,4]
        and [q['first_translation_readback'] for q in rel]==[490,503] and all(not q['observed_new_measured_cells'] for q in rel),'signed legs')
    for i,z in enumerate(replay):
        v=z['v']
        if 475<=v<=505:
            require(z['source']==(475 if v<502 else 502) and (z['next'][0]==0 and z['next'][1]<0 if v<489 else
                dist(z['next'],[-S,0.])<1e-9),'turn then reverse')
        for k,b in enumerate(z['gates']):
            require(b['direct'] and not b['veto'] and b['inside']==(v>=[502,506][k])==(b['score'] is None)
                and b['last']==[351,347][k] and (not b['inside'] or b['flags']==dict(
                    me=True,ph=True,v=False,ob=False,hard=False,fresh=(v==504 and k==0),expired=False)),'reader persistence')
        if i and v>506:require(aligned(replay[i-1]['pose'],z['pose']),'stationary entity')
    require((motion.T.A,motion.T.B,motion.T.S,motion.T.OFF[4])==(.485,.37,.04,(-12,0)),'envelope and offset')
    raw=dict(F=replay,maps=maps,trips=trips,bounds=BOUNDS,keys=GATES,lastGrowth=last_growth,origin=pos[474],
        body=[motion.T.A,motion.T.B],offset=list(motion.T.OFF[4]),cell=S,anchors=[351,347],
        samples=[dict(v=v,cells=gating[v-1]) for v in [347,351,474,475,489,501,502,503,505,506,507,1201]])
    record=dict(scope='Signed rolling only. Remainder reconstructed from saved lattice word, never issued. All near paths are CDR.',
        sources=PINS,observations=N,paired_byte_equal=2402,issue_steps=1200,wire_counts=used,
        receipts=arrivals,real_decisions=rel,displayed=[474,1201],stationary_intervals=695,
        last_growth=last_growth,delta_after_475=0,recorded_distance_m=distance,unique_maps=len(maps),map_bounds=BOUNDS,
        gates=GATES,gate_series=gating,events=[u for u in replay if u['loss']],frames=audit)
    STAGE.write_text(serialize(raw));AUDIT.write_text(fmt(record));print('stage',len(maps),STAGE.stat().st_size)
def render():
    template=(HERE/'rolling_viewer.html').read_text()
    payload=STAGE.read_text() if STAGE.exists() else HTML.read_text().split('<script id="evidence" type="application/json">')[1].split('</script>')[0]
    require(template.count('@@CODE@@')==template.count('@@DATA@@')==1,'template')
    HTML.write_text(template.replace('@@CODE@@',(HERE/'rolling_viewer.js').read_text()).replace('@@DATA@@',payload))
    a=json.loads(AUDIT.read_text());a['html_sha256']=digest(HTML);a['html_bytes']=HTML.stat().st_size
    AUDIT.write_text(fmt(a));print(a['html_bytes'],a['html_sha256'])
    if STAGE.exists():STAGE.unlink()
if __name__=='__main__':
    if '--render' not in sys.argv:load()
    if '--pack' not in sys.argv:render()
