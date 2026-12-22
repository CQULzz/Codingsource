"""Read the sealed Garage ingress DDS samples without ROS, simulation or planning.

From scout_ws: OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/ingress_wire.py
audit() is read-only. inspect('down') or inspect('up') requires that arm to be closed.
"""
from collections import defaultdict, Counter
from hashlib import sha256
from math import atan2, cos, dist, hypot, isfinite, pi, remainder, sin, tau
from struct import unpack_from, calcsize, error as StructError
import gzip
import json
import shlex
import zlib

from grade_run import ROOT, NEW as OLD, TICK, topics, pose_check, digest, read, check, load
from grade_control import examine, controller

WS=ROOT.parents[1]
P=ROOT/'ingress_protocol_01'
OUT=ROOT.parent/'visual/ingress_wire.json'
PREFLIGHT='84add7fc100f1179b2e8c6fbe9c870e1bd3adc7edb94b5638dbafeeb6fdbb705'
WINDOW=range(167,174)
NAMES=('ht','path','odom','navigation_status','execution_status')
ROUTE=('status','ok','revalidated','intermediate','prefix_source','planned_end','path_poses',
       'ingress','word','terminal_word','why','at_final_goal')
def wrap(a):return remainder(a,tau)
def xyz(t):return [t['map_x'],t['map_y'],t['z']]
def pose(t):return [t['map_x'],t['map_y'],t['yaw']]
def select(d,keys):return {k:d[k] for k in keys}
def run_name(way):return f'grade10_{way}_ingress_01'


class CDR:
    """XCDR1 little-endian. Alignment origin is just after the four-byte encapsulation."""
    def __init__(self,raw):
        check(raw[:4]==b'\0\1\0\0','unexpected CDR representation')
        self.data=memoryview(raw)[4:]
        self.i=0

    def unpack(self,fmt,align=4):
        self.i=(-(-self.i//align))*align
        v=unpack_from('<'+fmt,self.data,self.i)
        self.i+=calcsize('<'+fmt)
        return v

    def string(self):
        n,=self.unpack('I')
        self.i+=n
        check(n>0 and self.i<=len(self.data) and self.data[self.i-1]==0,'bad CDR string')
        return bytes(self.data[self.i-n:self.i-1]).decode('utf-8')

    def header(self,stamp):
        sec,ns=self.unpack('iI')
        check(0<=ns<10**9 and sec*10**9+ns==stamp and self.string()=='map','CDR header mismatch')

    def floats(self,n):
        data=list(self.unpack(str(n)+'d',8))
        check(all(map(isfinite,data)),'nonfinite CDR float')
        return data

    def finish(self):
        check(0<=len(self.data)-self.i<=3 and len(self.data)%4==0,'CDR trailing data')


def decode(raw,topic,stamp):
    c=CDR(raw)
    if topic.endswith('_status'):
        obj=json.loads(c.string())
        check(obj['stamp_ns']==stamp,'status CDR stamp')
    else:
        c.header(stamp)
        if topic=='ht':
            # Header and identity only. Never interpret grid layers as controller feedback.
            return {'raw_sha256':sha256(raw).hexdigest()}
        if topic=='odom':
            check(c.string()=='base_footprint','unexpected odometry child')
            x,y,z,a,b,d,w=c.floats(7)
            check(abs(hypot(a,b,d,w)-1)<1e-7,'odom quaternion')
            obj=dict(xyz=[x,y,z],xyzw=[a,b,d,w],yaw=atan2(2*(w*d+a*b),1-2*(b*b+d*d)))
            c.floats(36)
            obj['twist']=c.floats(6)
            c.floats(36)
        else:
            check(topic=='path','unknown CDR topic')
            n,=c.unpack('I')
            check(0<n<=len(raw)//64,'CDR pose count')
            obj=[]
            for _ in range(n):
                c.header(stamp)
                x,y,z,a,b,d,w=c.floats(7)
                check(abs(a)+abs(b)<1e-12 and abs(hypot(d,w)-1)<1e-12,'nonplanar Path quaternion')
                # The controller's planar() uses 2*atan2(z,w), not the Euler observation formula.
                obj.append([x,y,z,wrap(2*atan2(d,w))])
    c.finish()
    return obj


def archive(name,way):
    root=ROOT/name
    keys=('trajectory.jsonl','navigation.jsonl','run.json','protocol_check.json','finish.log','result.json')
    raw={k:(root/k).read_bytes() for k in keys}
    hashes={k:sha256(v).hexdigest() for k,v in raw.items()}
    meta,seal,result=(json.loads(raw[k]) for k in ('run.json','protocol_check.json','result.json'))
    finish=json.loads(raw['finish.log'].decode().strip().removeprefix('GARAGE_DONE '))
    tr=list(map(json.loads,raw['trajectory.jsonl'].splitlines()))
    stamps=[q['stamp_ns'] for q in tr]
    n=len(tr)
    check(seal['run']==name and seal['frames']==finish['frames']==result['frames']==n >= 174
          and stamps==[v*TICK for v in range(1,n+1)] and finish['stamp_ns']==finish['nav_ack_ns']==n*TICK
          and seal['reason']==finish['reason']==result['finished'] and result['audit_complete']
          and result['navigation_sha256']==hashes['navigation.jsonl'] and result['trajectory_sha256']==hashes['trajectory.jsonl']
          and seal['run_sha256']==hashes['run.json'] and seal['finish_sha256']==hashes['finish.log']
          and seal['process_log_sha256']==digest(root/'process.log'),'archive closure '+name)
    obs,exe=topics(raw['navigation.jsonl'],stamps)
    offset=[40.,39. if way=='down' else 49.]
    for i,t in enumerate(tr,1):
        ns=i*TICK
        nav=obs['navigation_status'][ns]
        check(nav['map_ns']==nav['plan_ns']==ns and nav['version']==i and nav['prefix_profile']=='probe',
              'version or time '+name)
        pose_check(t,obs['odom'][ns],offset,name+' v'+str(i))
        if i>1:
            check(t['source_version']==i-1 and t['nav_ack_ns']==t['source_plan_ns']==ns-TICK and
                  (not (t['signed_m'] or t['turn_rad']) or obs['navigation_status'][ns-TICK]['ok']),
                  'unapproved motion '+name+' v'+str(i))
    return dict(name=name,meta=meta,seal=seal,finish=finish,result=result,tr=tr,obs=obs,exe=exe,hashes=hashes)


def provenance(way,before,after):
    name=after['name']
    root=ROOT/name
    c=P/(way+'_capture')
    gate=after['seal']
    receipt=P/(way+'_exit.json')
    exit_record=read(receipt)
    ready,summary=read(c/'ready.json'),read(c/'summary.json')
    pre=read(P/'preflight.json')
    spec=pre['protocol']
    arm=spec['proposed'][way]
    check(digest(P/'preflight.json')==PREFLIGHT and digest(OLD/'released.json')==pre['baseline_release_sha256']
          and digest(P/(way+'_probe.json'))==pre['prepared_sha256'][way],'frozen preparation')
    check(exit_record['run']==arm['run']==name and exit_record['closed'] and exit_record['exit']==0
          and exit_record['command']==shlex.split(arm['command']) and exit_record['finish']==after['finish']
          and gate['pids_started_and_finished_cleanly']==exit_record['pids']
          and gate['receipt_sha256']==digest(receipt) and gate['observer_window_complete']
          and gate['observer_exit']==exit_record['observer_exit']==0 and gate['profile']['matches_preparation']
          and gate['profile']['navigation_sha256']==after['hashes']['navigation.jsonl']
          and gate['observer_pid']==ready['pid']==exit_record['observer_pid'],'run or observer receipt')
    bound=[P/'preflight.json',root/'run.json',root/'finish.log',root/'process.log',c/'ready.json']
    check(exit_record['hashes']=={str(k.relative_to(WS)):digest(k) for k in bound},'sealed files')
    check(ready['ready'] and ready['domain']==79 and ready['localhost_only'] and ready['versions']==list(WINDOW)
          and ready['topics']==['/scout/'+k for k in NAMES] and ready['script_sha256']==pre['observer_sha256']
          and summary==exit_record['observer_summary'] and summary['ok'] and not summary['failure']
          and not summary['missing'] and not summary['duplicates'] and summary['stop']=='window_closed'
          and all(summary['first_later_version'][k]>=174 for k in ('navigation_status','execution_status'))
          and digest(c/'records.jsonl')==summary['records_sha256'],'observer window')
    a,b=before['meta'],after['meta']
    check(a['arguments']==b['arguments']==arm['arguments'] and a['assets_sha256']==b['assets_sha256']==spec['assets_sha256']
          and a['python']==b['python'] and b['code_sha256']==spec['runtime_sha256'],'different launch or assets')
    def normalize(m):
        src=m['code_sha256']
        codes={k.split('/pinned/')[-1]:v for k,v in src.items()}
        check(len(codes)==len(src),'aliased module')
        return codes
    old,new=normalize(a),normalize(b)
    engine='scout_navigation/engine.py'
    check(old.keys()==new.keys() and [k for k in old if old[k]!=new[k]]==[engine] and
          old[engine]==spec['old_engine_sha256']==digest(OLD/'pinned'/engine) and
          new[engine]==spec['new_engine_sha256']==digest(P/'pinned'/engine),'changed source ledger')
    return dict(preflight_sha256=PREFLIGHT,exit_sha256=digest(receipt),records_sha256=summary['records_sha256'],
                baseline_engine_sha256=old[engine],candidate_engine_sha256=new[engine],
                changed_modules=[engine],recorded_modules=len(new),samples=summary['samples'])


def capture(way,after):
    folder=P/(way+'_capture')
    summary=read(folder/'summary.json')
    rows=list(map(json.loads,(folder/'records.jsonl').read_bytes().splitlines()))
    check(len(rows)==summary['samples'],'capture count')
    msgs=defaultdict(list)
    files=set()
    for row in rows:
        k,v,j=row['topic'],row['version'],row['index']
        fn=f'v{v:03d}_{k}_{j:02d}.cdr.gz'
        check(k in NAMES and v in WINDOW and row['stamp_ns']==v*TICK and fn==row['file']
              and fn not in files and j==len(msgs[v,k])+1,'unindexed CDR')
        files.add(fn)
        packed=(folder/fn).read_bytes()
        raw=gzip.decompress(packed)
        check(sha256(packed).hexdigest()==row['gzip_sha256'] and sha256(raw).hexdigest()==row['cdr_sha256']
              and len(raw)==row['cdr_bytes'],'CDR digest '+fn)
        msgs[v,k].append(decode(raw,k,v*TICK))
    check(files=={p.name for p in folder.glob('*.cdr.gz')},'unlisted samples')
    frames={}
    for v in WINDOW:
        ts=v*TICK
        counts={k:len(msgs[v,k]) for k in NAMES}
        check(counts==summary['counts'][str(v)] and all(n==1 for k,n in counts.items() if k!='execution_status'),
              'message counts')
        ht,path,od,nav=(msgs[v,k][0] for k in NAMES[:-1])
        ex=msgs[v,'execution_status']
        tr=after['tr'][v-1]
        obs=after['obs']
        o,p=obs['odom'][ts],obs['path'][ts]
        check(nav==obs['navigation_status'][ts] and ex==after['exe'][ts] and nav['ok'] and
              nav['stamp_ns']==nav['map_ns']==nav['plan_ns']==ts and nav['version']==v and
              all(x['entity_xyyaw']==pose(tr) and x['sync_nav'] and x['scene']=='garage' for x in ex),'status CDR')
        check(od['xyz']==o['xyz']==tr['odom_xyz'] and od['xyzw']==o['xyzw']==tr['odom_xyzw'] and
              abs(wrap(od['yaw']-o['yaw']))<1e-12 and dist([*od['xyz'][:2],od['yaw']],nav['measured_pose'][:3])<1e-12
              and dist([*od['xyz'][:2],od['yaw']],tr['odom_xyyaw'])<1e-12,'odometry CDR')
        length=sum(dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))
        check(len(path)==p['poses']==nav['path_poses']==len(nav['word'])+1 and
              path[0][:3]==p['start']==od['xyz'] and path[-1][:3]==p['end'] and path[1][:2]==p['next_xy']
              and all(abs(wrap(pt[3]-p[k]))<1e-12 for pt,k in zip((path[0],path[1],path[-1]),
              ('start_yaw','next_yaw','end_yaw'))) and abs(length-p['length_xy_m'])<1e-10
              and abs(length-nav['path_m'])<5.1e-6 and all(pt[2]==od['xyz'][2] for pt in path),'Path CDR')
        for a,b,symbol in zip(path,path[1:],nav['word']):
            d=dist(a[:2],b[:2]); w=wrap(b[3]-a[3])
            if symbol in 'FR':
                step=d if symbol=='F' else -d
                check(d>0 and abs(w)<1e-10 and dist(b[:2],[a[0]+step*cos(a[3]),a[1]+step*sin(a[3])])<1e-9,
                      'translation disagrees with serialized action')
            else:
                check(d<1e-10 and ((symbol=='+' and w>0) or (symbol=='-' and w<0)),'pivot disagrees with Path')
        frames[v]=dict(path=path,odom=od,nav=nav,execution=ex,raw_ht_sha256=ht['raw_sha256'],
                       summary_ht_sha256=obs['ht'][ts]['ht_sha256'],length_xy_m=length,
                       samples=[x for x in rows if x['version']==v])
    return frames


def compare(a,b):
    """Compare the same simulation frame only. Wall-clock receipt/scheduling times are excluded."""
    def fields(arm,v):
        t=arm['tr'][v-1]
        s=arm['obs']; ts=v*TICK
        nav=s['navigation_status'][ts]
        return dict(grid_root=nav['grid_root'],route=select(nav,ROUTE),word=nav['word'],ingress=nav['ingress'],
                    path_summary={k:x for k,x in s['path'][ts].items() if k!='received_ns'},
                    cloud=select(t,('cloud_sha256','points')),ht_cdr=s['ht'][ts]['ht_sha256'],
                    odometry=select(t,('odom_xyz','odom_xyzw','odom_xyyaw')),
                    entity=select(t,('map_x','map_y','x','y','z','roll','pitch','yaw','entity_xyzw')),
                    command=select(t,('signed_m','turn_rad')),
                    authorization=select(t,('source_version','source_plan_ns','nav_ack_ns')),
                    controller=select(t,('state','reason')),
                    navigation_status={k:x for k,x in nav.items() if k not in ('map_ms','planner_ms')})
    n=min(len(a['tr']),len(b['tr']))
    first={k:None for k in fields(a,1)}
    changes=Counter()
    details={}
    for v in range(1,n+1):
        old,new=fields(a,v),fields(b,v)
        for k in old:
            if old[k]==new[k]: continue
            changes[k]+=1
            if first[k] is None:
                first[k]=v
                details[k]=dict(probe=old[k],ingress=new[k])
    return dict(paired_frames=n,first_difference_v=first,first_difference_values=details,
                different_frames={k:changes[k] for k in first},
                unpaired_frames={r['name']:len(r['tr'])-n for r in [a,b]})


def step(arm,v,wire=None):
    """A path-received status is not the final receipt. Join the latter to the following stamp."""
    ts=v*TICK
    a,b=arm['tr'][v-1:v+1]
    ex=wire[v+1]['execution'] if wire and v+1 in wire else arm['exe'][ts+TICK]
    q,=[r for r in ex if r.get('source_version')==v and r['nav_ack_ns']==r['path_stamp_ns']==ts]
    check(q['stamp_ns']==b['stamp_ns']==ts+TICK and b['source_version']==v and
          b['nav_ack_ns']==b['source_plan_ns']==ts and q['entity_xyyaw']==pose(b) and
          q['state']==b['state']=='tracking' and q['reason']==b['reason'] and
          arm['obs']['navigation_status'][ts]['ok'],'execution authority v'+str(v))
    delta=[y-x for x,y in zip(xyz(a),xyz(b))]
    yaw=wrap(b['yaw']-a['yaw'])
    d,w=b['signed_m'],b['turn_rad']
    p,h=a['pitch'],a['yaw']
    prediction=[d*cos(p)*cos(h),d*cos(p)*sin(h),-d*sin(p)]
    e,ew=dist(delta,prediction),abs(wrap(yaw-w))
    check(e<2e-6 and ew<1e-7,'physical response v'+str(v))
    return dict(frame=v+1,stamp_ns=ts+TICK,receipt=q,
                receipt_source='execution_status CDR + navigation.jsonl' if wire and v+1 in wire else 'navigation.jsonl',
                actual_source='trajectory.jsonl / Gazebo entity',command_signed_m=d,command_turn_rad=w,
                actual_map_xyz_m=xyz(b),actual_world_xyz_m=[b[k] for k in ('x','y','z')],actual_yaw_rad=b['yaw'],
                actual_delta_xyz_m=delta,actual_xy_m=hypot(*delta[:2]),actual_xyz_m=hypot(*delta),actual_delta_yaw_rad=yaw,
                xyz_prediction_error_m=e,yaw_prediction_error_rad=ew)


def selection(frame,t,feedback):
    path=frame['path']
    nav=frame['nav']
    x,y=frame['odom']['xyz'][:2]
    yaw=frame['odom']['yaw']
    stamp=t['stamp_ns']
    received,=[q for q in frame['execution'] if q['path_stamp_ns']==stamp and q['state']=='tracking']
    initial=int(len(path)>1 and dist((x,y),path[0][:2])<1e-5 and abs(wrap(yaw-path[0][3]))<1e-5)
    check(initial==received['waypoint']==1,'path receipt index')
    tests=[]
    pitch=cos(t['pitch'])
    for index in range(initial,len(path)):
        tx,ty,_,heading=path[index]
        gap=hypot(tx-x,ty-y)
        err=wrap(heading-yaw)
        skip=gap<=1e-5 and abs(err)<1e-6
        tests.append(dict(index=index,symbol=nav['word'][index-1],xy_gap_m=gap,target_yaw_error_rad=err,skip=skip))
        if skip:continue
        d=w=0.
        if gap>1e-5:
            bearing=atan2(ty-y,tx-x)
            reverse=cos(heading-bearing)<0
            err=wrap(bearing-yaw+(pi if reverse else 0.))
            if abs(err)<1e-6:
                d=(-1 if reverse else 1)*min(.6*pitch*.1,gap)/pitch
        if not d:w=max(-.12,min(.12,err))
        check(index==feedback['receipt']['waypoint'] and abs(d-feedback['command_signed_m'])<1e-10
              and abs(w-feedback['command_turn_rad'])<1e-10,'selected CDR point or command')
        return dict(path_received=received,tests=tests,selected_index=index,selected_symbol=nav['word'][index-1],
                    skipped_indices=[q['index'] for q in tests if q['skip']],predicted_signed_m=d,predicted_turn_rad=w)
    raise ValueError('no selected point in moving window')


def all_selections(arm,baseline=None):
    """Join every original execution receipt to its decision, including those outside the CDR window."""
    rows=[]
    for v in range(1,len(arm['tr'])):
        ns=v*TICK
        nav=arm['obs']['navigation_status'][ns]
        path=arm['obs']['path'][ns]
        actual=step(arm,v)
        index=actual['receipt']['waypoint']
        received,=[q for q in arm['exe'][ns] if q['path_stamp_ns']==ns and q['state']=='tracking']
        check(received['waypoint']==1 and 1<=index<len(nav['word'])+1==path['poses'],'receipt index')
        if baseline is not None:
            prior=baseline['frames'][v-1]
            tests=prior['control']['tests']
            check(index==prior['feedback']['selected_action_1based'] and tests[-1]['index']==index,
                  'old controller verification')
        else:
            # The candidate selected its first successor throughout. No unrecorded point is needed.
            points=[[*path['start'][:2],path['start_yaw']],[*path['next_xy'],path['next_yaw']]]
            prediction=controller(arm['tr'][v-1],points,nav['word'],1)
            tests=prediction['tests']
            check(index==prediction['selected']==1 and
                  abs(prediction['signed_m']-actual['command_signed_m'])<1e-10 and
                  abs(prediction['turn_rad']-actual['command_turn_rad'])<1e-10,'first successor verification')
        check([t['index'] for t in tests if t['skip']]==list(range(1,index)),'unexpected skip sequence')
        rows.append(dict(decision=v,feedback=v+1,waypoint=index,symbol=nav['word'][index-1],
                         skipped=nav['word'][:index-1],command_signed_m=actual['command_signed_m'],
                         command_turn_rad=actual['command_turn_rad'],actual_xy_m=actual['actual_xy_m'],
                         actual_delta_yaw_rad=actual['actual_delta_yaw_rad']))
    return dict(intervals=len(rows),waypoint_counts=dict(Counter(str(q['waypoint']) for q in rows)),
                selected_symbols=dict(Counter(q['symbol'] for q in rows)),
                skipped_points=sum(len(q['skipped']) for q in rows),
                decisions_with_skips=[q for q in rows if q['skipped']],rows=rows)


def inspect(way):
    check(way in ('down','up'),'direction')
    name=run_name(way)
    check(not missing(way),'unsealed arm '+name)
    a=archive(f'grade10_{way}_probe_01',way)
    b=archive(name,way)
    identity=provenance(way,a,b)
    raw=capture(way,b)
    old=examine(load(a['name']))
    check(all(old['raw_sha256'][k]==a['hashes'][k] for k in ('trajectory.jsonl','navigation.jsonl','run.json')),
          'old audit identity')
    frames=[]
    for v in WINDOW:
        new=raw[v]
        x=old['frames'][v-1]
        o=step(a,v)
        n=step(b,v,raw)
        ctrl=selection(new,b['tr'][v-1],n)
        check(o['receipt']['waypoint']==x['feedback']['recorded_waypoint'],'old waypoint receipt')
        prev=dict(path_summary=x['published'],navigation=select(x,('status','word','grid_root','ingress','revalidated',
                  'path_poses','path_m','gate_margin','scored_gates','prior_gates')),tests=x['control']['tests'],
                  selected_index=o['receipt']['waypoint'],selected_symbol=x['feedback']['selected_symbol'],
                  skipped_indices=[q['index'] for q in x['control']['tests'] if q['skip']],feedback=o,
                  actual_map_xyz_m=xyz(a['tr'][v-1]),actual_yaw_rad=a['tr'][v-1]['yaw'])
        now=dict(path_xyz_yaw=new['path'],length_xy_m=new['length_xy_m'],odom=new['odom'],
                 navigation=new['nav'],execution=new['execution'],selection=ctrl,feedback=n,
                 actual_map_xyz_m=xyz(b['tr'][v-1]),actual_yaw_rad=b['tr'][v-1]['yaw'],
                 raw_ht_sha256=new['raw_ht_sha256'],summary_ht_sha256=new['summary_ht_sha256'],
                 raw_ht_matches_summary=new['raw_ht_sha256']==new['summary_ht_sha256'],samples=new['samples'])
        frames.append(dict(frame=v,stamp_ns=v*TICK,probe=prev,ingress=now))
    def summary(arm):
        return dict(name=arm['name'],frames=len(arm['tr']),hashes=arm['hashes'],
                    result=select(arm['result'],('mission_passed','arrived','finished','remaining_m','final_map_xyz')))
    before,after=all_selections(a,old),all_selections(b)
    paired=list(zip(before.pop('rows'),after.pop('rows')))
    def differences(fields):
        return [q['decision'] for q,r in paired if any(q[k]!=r[k] for k in fields)]
    motion=dict(probe=before,ingress=after,paired_intervals=len(paired),
                differing_waypoint_decisions=differences(['waypoint']),
                differing_selected_symbol_decisions=differences(['symbol']),
                differing_command_decisions=differences(['command_signed_m','command_turn_rad']),
                differing_physical_step_decisions=differences(['actual_xy_m','actual_delta_yaw_rad']))
    return dict(direction=way,probe=summary(a),ingress=summary(b),provenance=identity,
                comparison=compare(a,b),frames=frames,all_selections=motion,
                window=dict(decisions=len(frames),poses_decoded=sum(len(q['path']) for q in raw.values()),
                            skipped_probe=sum(len(r['probe']['skipped_indices']) for r in frames),
                            skipped_ingress=sum(len(r['ingress']['selection']['skipped_indices']) for r in frames),
                            matched_cdr_next_receipts=len(frames)-1,
                            matched_jsonl_only_next_receipts=1,
                            raw_ht_matches=sum(r['ingress']['raw_ht_matches_summary'] for r in frames)))


def missing(way):
    root=ROOT/run_name(way)
    required=[P/(way+'_exit.json'),root/'protocol_check.json',root/'result.json',root/'finish.log']
    return [str(k.relative_to(ROOT)) for k in required if not k.is_file() or not k.stat().st_size]


def audit():
    pending,invalid,runs={},{},{}
    for way in ('down','up'):
        name=run_name(way)
        absent=missing(way)
        if absent:
            pending[name]=absent
            continue
        try:
            runs[name]=inspect(way)
        except (ValueError,KeyError,TypeError,IndexError,EOFError,OSError,StructError,zlib.error) as exc:
            invalid[name]=str(exc)
    return dict(runs=runs,pending=pending,invalid=invalid,complete=len(runs)==2,
                scope=['只读已封存的同方向试验。complete 指两个单组归档及其 CDR 均通过本核验，不代表资源释放。',
                       '新组按小端 XCDR1 原始字节解码第 167–173 帧 Path 的全部姿态、里程计和两类状态。HT 只验头和摘要，不重算地图。',
                       'Path 使用 map 系，坐标为米，航向为弧度。Path 的 z 是发布时车体高度，不能当作后续坡面实测轨迹。',
                       '旧组只有 Path 摘要与动作串，其余路点离线展开。两组跳点均按冻结控制规则复算，最终选点取下一帧执行回执。',
                       '选点序号与 Path 下标一致，起点为 0。路径接收回执可先于导航确认，授权需关联下一帧的源版本、路径时间和确认时间。',
                       'all_selections 按决策帧归属下一帧的执行回执。comparison.command 按命令写入的回读帧比较。controller 仅含 state 和 reason。',
                       '新组第 173 帧的下一条执行消息超出 CDR 窗口，使用第 174 帧原始 JSONL。每条命令与相邻实体姿态差分分列。',
                       '同仿真时刻逐字段精确比较，时间单位为纳秒。排除墙钟接收时间与计算耗时。未成对的末尾不比较。'])


if __name__=='__main__':
    report=audit()
    OUT.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=1)+'\n')
    print('verified',list(report['runs']),'pending',report['pending'],'invalid',report['invalid'])
    if report['invalid']:raise SystemExit(1)
