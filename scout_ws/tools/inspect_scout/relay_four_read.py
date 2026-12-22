"""Tunnel120 relay01 single-arm raw audit. No search, environment scan or live log.
Run sequentially with nice 19, idle I/O, and single-thread BLAS. A comparison
is explicitly gated on the two independent four-arm approvals in relay_four_join.
"""
from pathlib import Path
from collections import Counter,defaultdict
from math import cos,sin,fsum,dist,hypot
from hashlib import sha256
from zipfile import ZipFile
import json,sys
import numpy as np
from draw import WS,OUT,require
from door_run import digest,canonical_sha,aligned
from tunnel120_run import grid,read_cdr,distance
from indoor391_map import read_wire
from sensor_run import command

ROOT=Path('/mnt/data/scout_research_20261219/sim77/tunnel120_relay01')
SIM=WS/'evidence/sim/relay_stdin_01'
EXP=WS/'evidence/exploration/relay_child_results'
N=1201;TICK=100_000_000
ARMS=['baseline','rolling','truncate','arrival']
GATES=[(-107,-24),(-103,0)]
PIN='19b2f5d6e32ce60c77dc0f8dbdfff36d3ae99b4351f1bfbb4a647aaf3aa8c47a'
def read(p):return json.loads(p.read_bytes())
def rows(p):return list(map(json.loads,p.read_bytes().splitlines()))
def save(p,d):p.write_text(json.dumps(d,separators=(',',':'),ensure_ascii=False,allow_nan=False)+'\n')
def stage(name):return OUT/('.relay120_'+name+'.json')

def release():
    require(digest(SIM/'final_release.json')==PIN,'wrong four-arm release')
    q=read(SIM/'final_release.json')
    require(q['order']==ARMS==[x['arm'] for x in q['checked_arms']] and q['trial']==str(ROOT) and
        q['GPU_use_released'] and not q['owned_simulations_running'] and not q['host_scan']['possible_simulator_owners']
        and q['locks_tested_and_released'] and digest(SIM/'reboot_20261222.json')==q['reboot_record_sha256'],'host gate')
    return q

def approve(name):
    sign=release()['checked_arms'][ARMS.index(name)];h=sign['sha256']
    require(len(sign['pids'])==7 and sign['observer']==N and sign['matched_packets']==N*2 and
        sign['steps']==N-1 and not sign['terminal_motion'],'signed counts')
    p=ROOT/name
    for k,z in dict(review=SIM/(name+'_review.json'),loaded=SIM/(name+'_loaded.json'),returned=SIM/(name+'_returned.json'),
                    host=SIM.parent/'foreground_v4'/('relay_'+name+'_after.json'),pidfd=SIM.parent/'relay_wallclock_01'/(name+'_host_exit.json'),
                    sweep=p/'sweep.json',release=p/'released.json',terminal=p/'feedback/terminal.json').items():
        require(digest(z)==h[k],name+' '+k)
    require(digest(EXP/(name+'.json'))==h['review'],'independent receipt differs')
    review=read(EXP/(name+'.json'));f=review['frozen_report'];r=read(SIM/(name+'_returned.json'))
    require(review['scored'] and review['arm']==f['policy']==name and f['primary_eligible'] and not f['problems']
        and f['metrics']['complete'] and f['issued_intervals']==1200 and f['consumer_archive']['matched_receiver_packets']==2*N
        and f['observations']['paired_count']==N and f['observer']==dict(matched=N,missing_versions=[])
        and review['identity']['trial']==str(ROOT) and review['sidecars'][name]['registered_return_code']==r['rc']==0
        and sign['returned_ns']==r['wall_ns'] and r['outputs']['released.json']==h['release'],'scoring gate')
    return sign,f

def audit(name):
    sign,f=approve(name);p=ROOT/name;b=p/'feedback';m=f['metrics'];seal=read(b/'seal.json')
    terminal=read(b/'terminal.json');tr=rows(b/'trajectory.jsonl');wire=read(p/'wire.json')
    pub=rows(b/'published_feedback.jsonl');jobs=rows(p/'planning_order.jsonl')
    joins=[u for u in jobs if u['kind']=='join'];issued=[u for u in jobs if u['kind']=='issued']
    require(f['closure']=={k+'_sha256':digest(b/(k+('.jsonl' if k=='trajectory' else '.json'))) for k in ('seal','closed','trajectory','terminal')}
        and seal['complete'] and seal['files']==read(p/'capture.json')['files'] and terminal['locked'] and not terminal['motion_issued']
        and len(tr)==len(joins)==len(issued)==N==terminal['frames'] and f['run']['release_sha256']==sign['sha256']['release']
        and seal['journal_sha256']==digest(p/'planning_order.jsonl') and digest(b/'published_feedback.jsonl')==f['wire']['published_feedback_sha256'],'closure')
    files={**seal['files'],**f['consumer_archive']['files']}
    require(len(files)==6 and all(digest(p/k)==h for k,h in files.items()),'archive hash')
    indices=[read(p/(a+'.json')) for a in ['rejection_cdr','consumer_cdr']]
    require(all(u['complete'] and u['paired_frames']==N for u in indices) and wire['complete'],'input completeness')
    messages=defaultdict(list);emitted=[];frames=[];arrivals=[];relay=[];loss=[];categories=Counter()
    for msg in wire['messages']:messages[msg['stamp_ns']].append(msg)
    area=np.zeros((1001,1001),bool);count=0;last_growth=0;active=None;wp=0;lastscore=[None,None]
    with ZipFile(p/'wire.zip') as out,ZipFile(p/'rejection_cdr.zip') as obs,ZipFile(p/'consumer_cdr.zip') as used:
        for v,t in enumerate(tr,1):
            tick=TICK*v;after=tr[v] if v<N else terminal;pack={};hashes={};reply=[]
            require(tick==t['stamp_ns']==joins[v-1]['ns']==issued[v-1]['ns'] and issued[v-1]['version']==v,'clock')
            for z in messages[tick]:
                k=z['topic'].split('/')[-1];raw=read_cdr(out,z,tick);data,txt=read_wire(raw,k,tick)
                if k=='execution_status':emitted.append(data);reply.append(data['state']);continue
                require(k not in pack,'duplicate');pack[k]=data;hashes[k]=z['sha256']
            require(set(pack)=={'navigation_status','path','actions'},'signed wire')
            for k in ('ht','odom'):
                a,u=[z['frames'][str(tick)]['/scout/'+k] for z in indices]
                require(a['sha256']==u['sha256']==joins[v-1]['hashes'][k],'source hashes')
                raw=read_cdr(obs,a,tick);hashes[k]=a['sha256']
                require(raw==read_cdr(used,u,tick),'receiver bytes')
                pack[k]=raw
            od=read_wire(pack['odom'],'odom',tick)[0]
            pose=[*od['xyz'][:2],od['yaw']];n=pack['navigation_status'];path=[[x,y,h] for x,y,z,h in pack['path']]
            require(aligned(pose,t['odom_xyyaw']) and aligned(pose,[t['x'],t['y'],t['yaw']]) and aligned(pose,n['measured_pose'])
                and n==after['source_status'] and v==n['version']==after['source_version']
                and tick==n['stamp_ns']==n['map_ns']==n['plan_ns']==after['nav_ack_ns']==after['source_plan_ns']
                and pack['actions']=={k:n[k] for k in ('stamp_ns','version','plan_ns','ok','word')}
                and n['ok']==bool(path) and len(path)==n['path_poses']
                and (not path or (aligned(path[0],pose) and aligned(path[-1],n['target']) and len(path)==len(n['word'])+1))
                and abs(fsum(dist(i[:2],j[:2]) for i,j in zip(path,path[1:]))-n['path_m'])<.000006,'nav, Path and acknowledgements')
            actual=kind=None
            if v<N:
                if path!=active or t['state']!='tracking':wp=int(len(path)>1)
                active=path;wp,ds,da=command(pose,path,wp);actual=[after['signed_m'],after['turn_rad']]
                require(dist(actual,[ds,da])<1e-7 and aligned([pose[0]+ds*cos(pose[2]),pose[1]+ds*sin(pose[2]),pose[2]+da],
                        after['odom_xyyaw']),'command readback')
                kind='forward' if ds>0 else 'reverse' if ds<0 else 'pivot' if da else 'arrival' if after['state']=='reached' else 'refusal'
                require((kind=='refusal')==(not path),'refused path not executed')
                categories[kind]+=1
            if t['state']=='reached':arrivals.append(v)
            ht,(cx,cy)=grid(pack['ht'],tick,pose)
            require(max(abs(cx),abs(cy))<=380,'union extents')
            tile=area[cx+380:cx+621,cy+380:cy+621];added=int(np.count_nonzero(ht['me']&~tile));tile|=ht['me'];count+=added
            if added:last_growth=v
            require(count==n['measured_cells']==f['observations']['cell_counts'][v-1],'HT measured area')
            gates=[]
            for j,(x,y) in enumerate(GATES):
                ij=(cx+120-x,cy+120-y)
                if min(ij)<0 or max(ij)>240:gates.append(None);continue
                ij2=240-ij[0],240-ij[1];z=float(ht['s4'][ij2])
                if np.isfinite(z):lastscore[j]=[v,z]
                gates.append(dict(ij=ij,score=z if np.isfinite(z) else None,
                    flags={k:bool(ht[k][ij2]) for k in ('me','ph','fresh','v','hard','ob','expired')}))
            a=n.get('relay')
            if a and a['start_version']==v:
                book=n['relay_book']
                require(n['status']=='verified_prefix' and a['head']==n['word'] and a['mode']==name
                    and a['ledger_sha256']==book['ledger_sha256'] and book['picks'][name]==a['index'],'relay choice')
                relay.append(dict(version=v,origin=pose,cut=path[-1],path_count=len(path),path_hash=hashes['path'],
                    ticks=a['ticks'],left=a['left_ticks'],whole=a['whole_ticks'],local_gain=a['local_gain'],whole_gain=a['whole_gain'],
                    remote=a['remote'],intent=a['intent_key'],attempt=a['attempt_key'],index=a['index'],picks=book['picks'],
                    remote_count=a['remote_predicted_count'],offered=len(book['rows']),legal_cuts=a['legal_cuts']))
            if n.get('relay_revoked'):
                q=n['relay_revoked'];e,=n['relay_gate_events'];j=GATES.index(tuple(e['key'][:2]));g=gates[j]
                require(g and e['key'][2]==4 and e['reason']=='no_score' and q['reason']=='tail_no_score'
                    and e['attempt_key']==relay[len(loss)]['attempt'] and v==q['version']==e['version']
                    and g['score'] is None and g['ij']==[(0,120),(0,96)][j] and g['flags']==dict(me=True,ph=True,
                        fresh=False,v=False,hard=False,ob=False,expired=False) and frames[-1]['keys'][j] is None,'actual revocation')
                loss.append(dict(version=v,old=q['start_version'],cause=q['reason'],key=e['key'],atom=e['atom'],
                    previous_live=lastscore[j],new=g,reissued=n['ok'],actual=actual))
            frames.append(dict(v=v,xyh=pose,actual=actual,kind=kind,measured=count,delta=added,path=len(path),
                state=t['state'],status=n['status'],reasons=n['decision_causes'],keys=gates if 474<=v<=507 else None,
                cdr=[hashes[k] for k in ('ht','odom','path','actions')],cloud=t['cloud_sha256']))
            if v%400==0:print(name,v,flush=True)
    require(pub==emitted and len(emitted)==f['wire']['execution_count'] and arrivals==f['wire']['arrivals']==m['arrival_versions']
            and last_growth==307 and int(area.sum())==count and sum(categories.values())==1200,'execution wire')
    twice=sum(x['measured']+y['measured'] for x,y in zip(frames,frames[1:]))
    metres=fsum(abs(x['signed_m']) for x in tr[1:]);reverse=fsum(max(0,-x['signed_m']) for x in tr[1:])
    vk=[z['v'] for z in frames if z['actual'] and any(z['actual'])]
    crossed=[next(u['v'] for u in frames if distance(u['xyh'],a,b)>3+1e-9) for a,b in [(0.,0.),(.465,.35),(.485,.37)]]
    require(twice==m['twice_cell_sum'] and twice/12500==m['integral_m2_s'] and abs(metres-m['distance_m'])<1e-7
        and abs(reverse-m['reverse_m'])<1e-7 and (1200-vk[-1])/10==m['no_motion']['longest_s']
        and categories['refusal']==m['refusals']['total_intervals'] and crossed==[m['first_crossing'][k]['version'] for k
            in ('center','whole_body','planner_envelope')],'per-arm measurements')
    r=f['relay']
    require([u['version'] for u in r['selections']]==[u['version'] for u in relay]
        and len(relay)==r['actual_dispatches'] and [u['version'] for u in loss]==m['invalidations']
        and not m['withdrawn_edges'] and not r['cuts'] and not r['changed_pose_opportunities'],'relay evidence')
    for start,end,selection in zip(relay,loss,r['selections'],strict=True):
        seq=frames[start['version']-1:end['version']-1];a=fsum(abs(q['actual'][0]) for q in seq)
        require(len(seq)==selection['actual_intervals'] and abs(a-selection['actual_distance_m'])<1e-7
            and not selection['reached'] and not selection['observed_new_measured_cells'] and
            not any(aligned(u['xyh'],start['cut']) for u in seq+[frames[end['version']-1]]),'cut not reached')
        start.update(real_intervals=len(seq),real_distance=a,real_gain=0,reached=False)
    for u in frames:
        if u['v']>vk[-1]:require(u['actual'] in (None,[0.,0.]),'stationarity')
    return dict(arm=name,review_sha256=sign['sha256']['review'],archives=files,closure=f['closure'],
        wire_counts=dict(dual_raw=N*2,execution_states=len(emitted),path=N,actions=N,nav=N),
        metric=dict(twice_cell_sum=twice,integral_m2_s=twice/12500,terminal_cells=count,final_m2=count/625,last_growth=last_growth,
            distance_m=metres,reverse_m=reverse,rotation_rad=fsum(abs(t['turn_rad']) for t in tr[1:]),
            first_exit=crossed,arrivals=arrivals,counts=categories,rest_from=vk[-1]+1,rest_intervals=1200-vk[-1],
            cuts_reached=0,pose_change_opportunities=0,withdrawn_edges=0),
        selections=relay,revocations=loss,frames=frames,measured_union_sha256=sha256(area.tobytes()).hexdigest())

if __name__=='__main__':
    for name in sys.argv[1:] or ARMS:
        require(name in ARMS,'not an admitted arm')
        data=audit(name);save(stage(name),data)
        print('individual check',name,digest(stage(name)),flush=True)
