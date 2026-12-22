"""Read the interrupted, released Tunnel120/v31a rate prefix. No extrapolation.

No ROS, planner, simulator, score, restart or polling. Only v1–580 observations
and v1–579 authorized decision intervals. Run from scout_ws with python3 -B.
"""
from collections import Counter,defaultdict
from hashlib import sha256
from math import cos,sin,hypot,dist,fsum
from pathlib import Path
from zipfile import ZipFile
import json
import sys
import numpy as np
from draw import WS,OUT,require
from garage_hits import CDR,digest
from indoor391_map import read_wire,KEYS
from door_run import aligned
from sensor_run import command

ROOT=Path('/mnt/data/scout_research_20261219/sim77/tunnel120_v31a')
STUDY=WS/'evidence/exploration/tunnel120_v3_1'
POLICIES=('rate_path_ticks','approx_path_ticks','pair_path_ticks','frontier_nearest_ticks')
MARKERS=('feedback/terminal.json','feedback/seal.json','feedback/closed.json','result.json','released.json','sweep.json')
TICK=100_000_000
N=580
EXPECTED=1201
REF=WS/"evidence/sim/tunnel120_v31a"
PREVIEW=WS/"evidence/exploration/tunnel120_v31a/v528_preview.json"
S=.04
MESH='80881a47c99a53126daa58214df365dac238c19de806ac5100d0451240ba59c8'
STUDY_SHA='197fcd3e514458a33b0a542cb0e9f6010b2f06459997f38b11fb6dc4cdc05150'


def read(p):return json.loads(p.read_bytes())
def rows(p):
    with p.open('rb') as f:
        for raw in f:
            require(raw.endswith(b'\n'),'incomplete line '+p.name)
            yield json.loads(raw)


def canonical(obj):
    return sha256(json.dumps(obj,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def distance(p,a,b):
    x,y,t=p
    return hypot(max(0,abs(x*cos(t)+y*sin(t))-a),max(0,abs(y*cos(t)-x*sin(t))-b))


def read_cdr(z,m,ns):
    raw=z.read(m['name'])
    require(m['stamp_ns']==ns and len(raw)==m['bytes'] and sha256(raw).hexdigest()==m['sha256'],'CDR checksum')
    return raw


def grid(blob,ns,pose):
    c=CDR(blob,ns)
    s,lx,ly,x,y,z,u,v,w,q=[c.number('d') for _ in range(10)]
    i,j=round(x/S),round(y/S)
    require((s,lx,ly,z,u,v,w,q)==(S,S*241,S*241,0.,0.,0.,0.,1.) and
            dist([x,y],[i*S,j*S])<1e-8 and max(abs(x-pose[0]),abs(y-pose[1]))<=.020001,'map registration')
    require([c.string() for _ in range(c.number('I'))]==KEYS and
            [c.string() for _ in range(c.number('I'))]==['h'] and c.number('I')==len(KEYS),'layer names')
    a={}
    for key in KEYS:
        dims=[(c.string(),c.number('I'),c.number('I')) for _ in range(c.number('I'))]
        require(dims==[('column_index',241,241**2),('row_index',241,241)] and
                c.number('I')==0 and c.number('I')==241**2,'layer dimensions')
        a[key]=np.frombuffer(c.take(241**2*4),dtype='<f4').reshape(241,241).T[::-1,::-1]
    require(c.number('H')==c.number('H')==0 and c.at==len(c.data),'CDR wrap and trailer')
    for k in KEYS[1:8]:
        require(np.all((a[k]==0)|(a[k]==1)),'flag domain')
        a[k]=a[k].astype(bool)
    require(not np.any(a['me']&a['ob']|a['hard']&~a['ob']|a['fresh']&~a['me']),'map masks')
    scores=a['me']&a['ph']&a['v']&~a['ob']
    for k in KEYS[8:]:
        require(np.array_equal(np.isfinite(a[k]),scores),'directional validity')
    return a,(i,j)


def spells(intervals,mask):
    out=[];start=None
    for i,flag in enumerate([mask(x) for x in intervals]+[False]):
        if flag and start is None:start=i
        if not flag and start is not None:
            out.append(dict(first_command_v=start+1,last_command_v=i,through_entity_v=i+1,
                            duration_s=(i-start)/10,right_censored=i==len(intervals)))
            start=None
    return dict(total_s=sum(q['last_command_v']-q['first_command_v']+1 for q in out)/10,
                longest_s=max((q['duration_s'] for q in out),default=0),spells=out)


def closure(root):
    require(root==ROOT/POLICIES[0] and not any((root/name).exists() for name in MARKERS[:3]),
            'review closure status before reading this diagnostic')
    ref=read(REF/'prefix_check.json');released=read(REF/'rate_after.json');summary=read(REF/'rate_prefix.json')
    r,rel,sw=[read(root/k) for k in MARKERS[3:]]
    require(r==summary['result']==ref['outcome'] and r['reason']=='incomplete'
            and r['error'].startswith('ExternalShutdownException') and r['entity_frames_at_stop']==N
            and not r['terminal_verified'] and not summary['sealed'] and not summary['closed']
            and rel==released['earlier_release'] and released['lock_released'] and released['earlier']==str(root)
            and rel['owned_simulations_running']==0 and rel['GPU_use_released'] and len(rel['confirmed_pids'])==5
            and sw['ok'] and sw['poses']==N and sw['mesh_sha256']==MESH==digest(root/'feedback/gazebo_mesh.f64')
            and ref['final_experiment_valid']==False and ref['expected']==EXPECTED and
            ref['formal_120s_integral'] is None and digest(STUDY/'checked.json')==STUDY_SHA,'released incomplete prefix')
    hashes={**ref['files_sha256'],**read(root/'capture.json')['files'],
            'planning_order.jsonl':ref['journal_digest'],'consumer_cdr.zip':read(root/'consumer_cdr.json')['sha256']}
    require(all(digest(root/k)==h for k,h in hashes.items()) and
            hashes['feedback/trajectory.jsonl']==sw['trajectory_sha256'],'archive binding')
    hashes['feedback/published_feedback.jsonl']=digest(root/'feedback/published_feedback.jsonl')
    return ref,sw,hashes


def geometry():
    for file in ('motion.py','lattice.py'):
        k='src/scout_navigation/scout_navigation/'+file
        require(digest(WS/k)==digest(STUDY/'build_frozen'/k),'local geometry revision')
    sys.path.insert(0,str(WS/'src/scout_navigation'))
    from scout_navigation.motion import measured_sweep
    sys.path.pop(0)
    return measured_sweep


def order(p,status,observations,feedback,ref):
    prev='0'*64; joined=None; issued={}; count=0
    for seq,q in enumerate(rows(p),1):
        h=q.pop('sha256')
        require(q['seq']==seq and q['prev']==prev and canonical(q)==h,'journal chain')
        prev=h
        if q['kind']=='execution':
            require(joined is None and json.loads(q['raw'])==feedback[count],'consumed feedback')
            count+=1
        elif q['kind']=='join':
            require(joined is None and q['ns']==(len(issued)+1)*TICK and
                    q['hashes']=={k:observations[str(q['ns'])]['/scout/'+k]['sha256'] for k in ('ht','odom')},
                    'planner sensor identity')
            joined=q['ns']
        elif q['kind']=='consumer_fault':
            require(joined==N*TICK and len(issued)==N-1 and h==ref['chain_final'],'unexpected shutdown boundary')
        else:
            v=len(issued)+1;n=status[v-1];study=q['study']
            if v==528:require(h==read(PREVIEW)['issued_chain'],'v528 preview ledger')
            require(q['kind']=='issued' and q['ns']==joined==v*TICK and q['version']==v and
                    study['ok']==n['ok'] and study['status']==n['status'] and study['policy']==p.parent.name and
                    q['stable_sha256']==canonical({k:x for k,x in n.items() if k not in ('map_ms','planner_ms')}) and
                    q['choice_sha256']==canonical(n.get('exploration_choice')),'issued receipt')
            issued[v]=study;joined=None
    require(len(issued)==N-1 and count==len(feedback) and prev==ref['chain_final'],'journal end')
    return issued


from tunnel120_sites import diagnose


def audit(policy=POLICIES[0]):
    require(policy in POLICIES,'unregistered arm')
    p=ROOT/policy
    ref,sweep,hashes=closure(p)
    measured_sweep=geometry()
    track=list(rows(p/'feedback/trajectory.jsonl'))
    feedback=list(rows(p/'feedback/published_feedback.jsonl'))
    require(len(track)==N and aligned(track[0]['odom_xyyaw'],[0,0,0]),'entity count and origin')
    nav=[q['source_status'] for q in track[1:]]
    receiver,consumer,wire=[read(p/(stem+'.json')) for stem in ('rejection_cdr','consumer_cdr','wire')]
    for g in (receiver,consumer):
        require(not g['complete'] and g['continuous_pairs']==g['paired_frames']==len(g['frames'])==N and
                g['tick_ns']==TICK and g['expected_count']==EXPECTED,'dual prefix continuity')
    journal=order(p/'planning_order.jsonl',nav,receiver['frames'],feedback,ref)
    index=defaultdict(lambda:defaultdict(list))
    for m in wire['messages']:index[m['stamp_ns']][m['topic'].split('/')[-1]].append(m)
    boxes=np.array([[round(z/S) for z in q['odom_xyyaw'][:2]] for q in track],dtype=int)
    lo=boxes.min(0)-123;size=boxes.max(0)-lo+124
    world={k:np.zeros(tuple(size),dtype=bool) for k in ('direct','seen','veto','hard','driven')}
    world['scores']=np.full(tuple(size)+(8,),np.nan,dtype=np.float32)
    world['minimum']=np.ones(tuple(size)+(8,),dtype=np.float32)
    frames=[];published=[];active=[];wp=0;visited=set();last_pose=None
    with ZipFile(p/'rejection_cdr.zip') as obs,ZipFile(p/'consumer_cdr.zip') as log,ZipFile(p/'wire.zip') as trace:
        require(len(obs.namelist())==len(log.namelist())==2*N and
                len(trace.namelist())==len(wire['messages']),'raw archive coverage')
        for v,t in enumerate(track,1):
            ns=v*TICK;pose=t['odom_xyyaw']
            require(t['stamp_ns']==ns and aligned(pose,[t['x'],t['y'],t['yaw']]),'timed entity')
            pair=receiver['frames'][str(ns)]
            for k in ('/scout/ht','/scout/odom'):
                raw=read_cdr(obs,pair[k],ns)
                require(raw==read_cdr(log,consumer['frames'][str(ns)][k],ns),'consumer and observer bytes differ')
                if k.endswith('ht'):a,(cx,cy)=grid(raw,ns,pose)
                else:
                    od=read_wire(raw,'odom',ns)[0]
                    require(aligned([*od['xyz'][:2],od['yaw']],pose),'raw odometry')
            msg=index[ns];decoded={}
            for m in sorted(msg['execution_status'],key=lambda x:x['seq']):
                published.append(read_wire(read_cdr(trace,m,ns),'execution_status',ns)[0])
            sl=np.s_[cx-lo[0]-120:cx-lo[0]+121,cy-lo[1]-120:cy-lo[1]+121]
            world['seen'][sl]|=a['me'];world['hard'][sl]|=a['hard']
            world['veto'][sl]&=~a['fresh'];world['veto'][sl]|=a['ob']|world['hard'][sl]
            world['direct'][sl]=a['me']&~world['veto'][sl]
            if v<=528:
                for k in range(8):
                    grid_k=a['s'+str(k)]
                    world['scores'][sl[0],sl[1],k]=grid_k
                    low=world['minimum'][sl[0],sl[1],k]
                    np.fmin(low,grid_k,out=low)
            for x,y in measured_sweep(last_pose,pose):world['driven'][x-lo[0],y-lo[1]]=True
            last_pose=pose;visited.add(tuple(boxes[v-1]))
            count=int(world['seen'].sum());undriven=int(np.count_nonzero(world['direct']&~world['driven']))
            if v==N:
                require(set(msg)=={'execution_status'} and count==ref['last_direct_cells'],'v580 has no issue')
                frames.append(dict(v=v,t_s=(v-1)/10,pose=pose,body_distance_m=distance(pose,.465,.35),
                    envelope_distance_m=distance(pose,.485,.37),center_distance_m=hypot(*pose[:2]),
                    cells=count,measured_m2=count/625,undriven_cells=undriven,ok=None,readback=t['state'],
                    ht_sha256=pair['/scout/ht']['sha256'],cloud_sha256=t['cloud_sha256'],outgoing=None))
                continue
            n=nav[v-1];ack=track[v]
            require(ns==n['stamp_ns']==n['map_ns']==n['plan_ns']==ack['nav_ack_ns']==ack['source_plan_ns']
                    and ack['source_version']==n['version']==v and aligned(pose,n['measured_pose']),'same-stamp receipt')
            for k in ('actions','path','navigation_status'):
                m,=msg[k]
                decoded[k],text=read_wire(read_cdr(trace,m,ns),k,ns)
            path=[[x,y,h] for x,y,z,h in decoded['path']]
            require(decoded['navigation_status']==n and decoded['actions']=={k:n[k] for k in
                    ('stamp_ns','plan_ns','version','ok','word')} and bool(path)==n['ok'] and
                    len(path)==n['path_poses'] and (not path or aligned(path[0],pose)),'Path / status / action')
            require(count==n['measured_cells'] and abs(count/625-n['measured_m2'])<1.e-7 and
                    n['direct']==int(world['direct'].sum()) and undriven==n['untraversed_cells'],'registered terrain')
            require(n['executed_support_cells']==n['executed_prior_cells']+n['executed_measured_cells'] and
                    n['executed_support_cells']>0 and not n['executed_unsupported_cells'] and
                    not n['executed_hard_cells'] and (v<60 or not n['executed_prior_cells']),'sweep provenance')
            study=journal[v]
            if v==528:
                snapshot=diagnose(world,lo,visited,study,n,read(PREVIEW),canonical)
            choice=n.get('exploration_choice') or {}
            audit=choice.get('route_audit') or choice.get('traditional_audit') or {}
            menu=audit.get('menu') or study.get('denied_menu') or {}
            ports=[]
            if (study['fresh'] or not n['ok']) and not menu.get('bootstrap'):
                for x,y in sorted({tuple(o[:2]) for o in menu.get('ports',[])}):
                    clearance=min(hypot(x-u,y-w)*S for u,w in visited)
                    ports.append(dict(cell=[x,y],xy_m=[x*S,y*S],clearance_m=clearance,
                                      undriven_site=clearance>hypot(.485,.37)+S/2**.5+.100001,
                                      direct=bool(world['direct'][x-lo[0],y-lo[1]])))
            f=dict(v=v,t_s=(v-1)/10,pose=pose,body_distance_m=distance(pose,.465,.35),
                   envelope_distance_m=distance(pose,.485,.37),center_distance_m=hypot(*pose[:2]),
                   cells=count,measured_m2=count/625,undriven_cells=undriven,sites=n.get('sites'),
                   unvisited_sites=n.get('unvisited_sites'),ports=ports,goal=n.get('target'),status=n['status'],
                   ok=n['ok'],path_poses=len(path),fresh=study['fresh'],decision_id=n.get('decision_id'),
                   prior_cells=n.get('executed_prior_cells'),prior_gates=n.get('prior_gates'),bootstrap=n.get('bootstrap'),withdrawn=study['withdrawn'],why=study.get('why'),
                   causes=study.get('causes'),failures=study.get('first_failures'),readback=t['state'],
                   ht_sha256=pair['/scout/ht']['sha256'],cloud_sha256=t['cloud_sha256'],outgoing=None)
            if v<N:
                d,w=ack['signed_m'],ack['turn_rad']
                if path:
                    if path!=active or t['state']!='tracking':wp=int(len(path)>1)
                    wp,dx,da=command(pose,path,wp)
                    active=path if wp<len(path) else []
                    require(dist([dx,da],[d,w])<1e-8 and ack['state']==('tracking' if active else 'reached'),
                            'recovered approved motion')
                else:
                    active=[];wp=0
                    require(not n['word'] and not decoded['actions']['word'] and d==w==0 and
                            ack['state']=='stopped' and aligned(ack['odom_xyyaw'],pose),'residual movement after refusal')
                require(aligned([pose[0]+d*cos(pose[2]),pose[1]+d*sin(pose[2]),pose[2]+w],ack['odom_xyyaw'])
                        and abs(d)<=.060001 and abs(w)<=.120001 and not(d and w),'actual readback')
                f['outgoing']=dict(d_m=d,w_rad=w,read_v=v+1,state=ack['state'],reason=ack['reason'])
            frames.append(f)
    require(published==feedback and all(digest(p/k)==hashes[k] for k in MARKERS[3:]),'unchanged source')
    moves=frames[:-1]
    for a,b in zip(moves,frames[1:]):a['outgoing']['new_cells']=b['cells']-a['cells']
    distances=fsum(abs(t['outgoing']['d_m']) for t in moves)
    require(abs(distances-sweep['distance_m'])<1e-7,'independent distance')
    stalls={k:spells(moves,mask) for k,mask in {
        'no_translation':lambda r:not r['outgoing']['d_m'],
        'no_motion':lambda r:not(r['outgoing']['d_m'] or r['outgoing']['w_rad']),
        'refusal':lambda r:not r['ok'],'no_growth':lambda r:r['outgoing']['new_cells']==0}.items()}
    first={k:next((t['v'] for t in frames if t[k]>3+1e-9),None) for k in
           ('center_distance_m','body_distance_m','envelope_distance_m')}
    denied=[f for f in moves if not f['ok']]
    require([t['v'] for t in denied]==list(range(475,580)) and
            all(t['causes']==['no_positive_gain_within_budget'] and t['status']=='no_verified_service'
                and journal[t['v']]['menu_sha256']==snapshot['menu_sha256']
                and canonical(journal[t['v']]['denied_menu'])==snapshot['menu_sha256'] for t in denied),
            'denied menu chronology')
    snapshot['different_menus_during_refusal']=len({journal[t['v']]['menu_sha256'] for t in denied})
    snapshot['distinct_evidence_hashes_during_refusal']=len({journal[t['v']]['evidence_sha256'] for t in denied})
    reached=[];selections=[r for r in moves if r['ok'] and r['fresh']]
    for r in selections:
        f,=[x for x in moves if x['decision_id']==r['decision_id'] and x['outgoing']['state']=='reached']
        q=frames[f['v']]
        require(aligned(q['pose'],r['goal']) and not f['outgoing']['d_m'] and not f['outgoing']['w_rad'],
                'stationary station confirmation')
        reached.append(dict(id=r['decision_id'],issued_v=r['v'],ack_v=q['v'],ack_s=q['t_s'],pose=q['pose'],
                            bootstrap=r['bootstrap'],area_m2=q['measured_m2']))
    last_gain=max(q['v'] for t,q in zip(moves,frames[1:]) if t['cells']!=q['cells'])
    last_translation=max(t['v']+1 for t in moves if t['outgoing']['d_m'])
    last_motion=max(t['v']+1 for t in moves if t['outgoing']['d_m'] or t['outgoing']['w_rad'])
    require(len(reached)==7 and reached[-1]['ack_v']==475 and last_gain==307 and last_motion==474
            and len(published)==1271 and len(wire['messages'])==3*(N-1)+len(published),'cutoff facts')
    return dict(arm=policy,root=str(p),raw_sha256=hashes,reference_sha256={str(q.relative_to(WS)):digest(q) for q in
                [PREVIEW,REF/'rate_after.json',REF/'rate_prefix.json',REF/'prefix_check.json']},first_outside_v=first,
                scope='Interrupted Tunnel simulation, v1–580 only. No formal score, no inference after v580.',
                duration_s=(N-1)/10,registered_observations=EXPECTED,closed=False,formal_120s_score=None,
                observed_pairs_each=N,matched_raw_sensor_messages=2*N,issued_receipts=N-1,arrival_stations=reached,
                last_translation_read_v=last_translation,last_motion_read_v=last_motion,last_new_cells_v=last_gain,
                last_prior_body_v=max(t['v'] for t in moves if t['prior_cells']),
                last_prior_gate_in_plan_v=max(t['v'] for t in moves if t['prior_gates']),
                stalls=stalls,distance_m=distances,snapshot=snapshot,reverse_m=fsum(max(0,-t['outgoing']['d_m']) for t in moves),
                refusals_by_status=Counter(t['status'] for t in denied),feedback_events=len(published),
                zero_motion_on_all_denials=True,frames=frames)


if __name__=='__main__':
    data=audit()
    dest=OUT/'tunnel120_prefix.json'
    dest.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(dest)
