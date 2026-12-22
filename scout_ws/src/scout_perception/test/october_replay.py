"""October only. Preflight and verify do not create a node. Use the isolated launcher to run."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from pathlib import Path
from time import monotonic_ns, sleep
import json
import os
import runpy
import tempfile

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.serialization import deserialize_message

import archive_second as old
import october_input as source
from scout_navigation.messages import decode_grid, stamp_ns, xytheta
from scout_perception.bag import matrix, time_ns
from scout_perception.runtime import WEIGHTS
from scout_perception.upstream import WEIGHT, MODEL
from archive_second import TYPES, ROOT, FROZEN, require, read_frame, stamp, put, save, digest

N=358
PRE=Path('evidence/perception/october_input/first.json')
PRE_SHA='7c8b9180b0a1a1df6c78b1a5c2b0c6c3899f0643cb1675bf24e8d7bad65c5685'
DRIVER=PRE.parent/'clock_metadata.json'
CLOCK_SHA='b3c70261a4df13967ad403bc97fc98bae3291cefdaefae797d48920fd6947983'
INPUT_SHA='f911fdf1d94314f94256732cf1b6933561feb337f7669875050cd0c0247c6876'
OLD=Path('/mnt/data/scout_research_20261219/real86.3mx6dmo1')
TOOLS=Path('src/scout_perception/test')
ENTRY=('october_input.py','october_clock_metadata.py','october_replay.py',
       'october_process.py','october_replay.launch.py','october_replay.sh','october_protocol_check.py',
       'archive_second.py')
PRIMARY=('points','elevation','ht','odom','path','global_path','navigation_status','untraversed')
WAIT_NS=240*10**9
PROFILE=dict(domain=86,localhost=True,sim_prior=False,mode='navigation',goal='auto',policy='pair',
             search_profile='baseline',update_profile='full',prefix_profile='progress',
             terrain_profile='flat',variance_profile='t119',rate=1.,max_frames=0,hold=False,
             sync_nav=True,step=False,rviz=False,use_sim_time=True)


def parameters(role):
    if role=='planner':
        names=('use_sim_time','search_profile','update_profile','prefix_profile','mode','policy','sim_prior')
        extra=dict(frame_id='map',goal_topic='/goal_pose',default_goal=PROFILE['goal'])
    elif role=='producer':
        names=('use_sim_time','rate','max_frames','hold','step','sync_nav','variance_profile','terrain_profile')
        extra=dict(source='bag',bag=str(source.BAG),weights=str(WEIGHTS))
    else:
        raise ValueError(role)
    return {k:PROFILE[k] for k in names}|extra


def read(p):
    return json.loads(p.read_text())


def atomic(path,row):
    tmp=path.with_suffix('.partial')
    with tmp.open('x') as f:
        json.dump(row,f,allow_nan=False,separators=(',',':'))
    os.link(tmp,path)
    tmp.unlink()


def guard(folder=None):
    require(os.getenv('ROS_DOMAIN_ID')=='86' and os.getenv('ROS_LOCALHOST_ONLY')=='1' and
            not os.getenv('ROS_DISCOVERY_SERVER'),'local 86 only')
    if folder is not None:
        require(folder==folder.resolve(strict=True) and folder.is_dir() and folder.parent==ROOT and
                folder.name.startswith('oct86.') and folder.stat().st_uid==os.getuid(),'output path')


def inputs():
    require(digest(PRE)==PRE_SHA and digest(DRIVER)==CLOCK_SHA and digest(Path(source.__file__))==INPUT_SHA,
            'changed October input or clock evidence')
    material=read(PRE)
    rows=material['paired']
    require(len(rows)==N and material['db_sha256']==source.DB and material['metadata_sha256']==source.META,
            'input binding')
    require(all(a['index']==i and a['bracket'][0]<=a['ns']<=a['bracket'][1] and
                max(a['odom_arrivals'])<=a['arrival']==a['released'] for i,a in enumerate(rows,1)),
            'bracket availability')
    return rows


def provenance():
    hashes=old.sources()
    for name in ENTRY:
        hashes[str(TOOLS/name)]=digest(TOOLS/name)
    hashes['tools/check_replay.py']=digest(FROZEN/'tools/check_replay.py')
    return hashes


def preflight():
    guard()
    # This verifies the earlier experiment's fixed installation, not its inputs as this run's calibration.
    installed=old.preflight()
    prior=read(OLD/'manifest.json')
    now=provenance()
    previous={k:v for k,v in prior['source_sha256'].items() if k.startswith(('install/','src/scout_'))}
    require(previous and all(now.get(k)==v for k,v in previous.items()),'different original runtime')
    require(installed['profile']=={k:v for k,v in PROFILE.items() if k in installed['profile']} |
            {'local_only':True},'frozen flags differ')
    rows=inputs()
    require(digest(source.BAG/'metadata.yaml')==source.META and
            source.DB==read(source.BAG.parent/'motion_members.json')[source.NAME+'_0.db3'],'DB binding')
    require(digest(FROZEN/'src/scout_perception/scout_perception/bag.py')==read(PRE)['prior_input_reader'],
            'interpolation or XYZ code drift')
    require(digest(WEIGHTS)==WEIGHT,'unexpected model weights')
    return dict(frozen_install=str(FROZEN.resolve()),original_archive=str(OLD),comparison_version=installed['git_versions'],
                installed_runtime=installed['runtime'],prior_files_checked=len(previous),profile=PROFILE,
                parameters={k:parameters(k) for k in ('planner','producer')},
                input_git='74b12a3e12e7a55b02e27a3c9f5804b3dd8f4c0e',input_sha256=PRE_SHA,
                native_clock_sha256=CLOCK_SHA,db_sha256=source.DB,metadata_sha256=source.META,
                source_sha256=now,inputs=str(PRE),bag=str(source.BAG),weight_sha256=WEIGHT,model_sha256=MODEL,
                mapper_sources=installed['mapper_sources'],available_bytes=installed['available_bytes'],
                frames=N,first_ns=rows[0]['ns'],last_ns=rows[-1]['ns'],raw_topics=sorted(TYPES),
                primary_topics=PRIMARY,clock='CLOCK_MONOTONIC, local release just before XYZ and GPU process',
                control=False,scope='Recorded motion only. Interpolate one pose at every original scan header.')


def make_run():
    config=preflight()
    folder=Path(tempfile.mkdtemp(prefix='oct86.',dir=ROOT))
    guard(folder)
    for key in ('frames','consumer','producer','released','roslog','input'):
        (folder/key).mkdir()
    for path in (PRE,DRIVER,*(TOOLS/n for n in ENTRY)):
        put(folder/'input'/path.name,path.read_bytes())
    save(folder/'manifest.json',config)
    return folder


def check_run(folder):
    guard(folder)
    manifest=read(folder/'manifest.json')
    require(manifest['profile']==PROFILE and manifest['frames']==N and not manifest['control']
            and manifest['bag']==str(source.BAG) and manifest['source_sha256']==provenance(),'profile or source changed')
    require(digest(folder/'input'/PRE.name)==PRE_SHA and digest(folder/'input'/DRIVER.name)==CLOCK_SHA
            and all(digest(folder/'input'/n)==manifest['source_sha256'][str(TOOLS/n)] for n in ENTRY),
            'input copy drift')
    require(manifest['parameters']=={k:parameters(k) for k in ('planner','producer')} and
            manifest['input_sha256']==PRE_SHA and manifest['db_sha256']==source.DB and
            manifest['weight_sha256']==WEIGHT and manifest['model_sha256']==MODEL,'different run contract')
    return manifest


def fingerprint(grid,odom):
    # Hash consumed fields, not uninitialised alignment bytes in separately serialized CDRs.
    p=decode_grid(grid)
    require(stamp_ns(odom.header)==int(p['ns']) and grid.header.frame_id==odom.header.frame_id=='map' and
            odom.child_frame_id=='base_footprint','consumer pair')
    h=sha256(np.array([int(p['ns'])],'<i8').tobytes()+np.asarray(p['xy'],'<f8').tobytes())
    for key in ('h','me','ph','v','hard','fresh','ob','s'):
        h.update(key.encode())
        h.update(np.ascontiguousarray(p[key]).tobytes())
    pose=odom.pose.pose
    values=np.r_[matrix(pose.orientation,pose.position).ravel(),odom.twist.twist.linear.x]
    return dict(ht_fields=h.hexdigest(),odom_fields=sha256(np.asarray(values,'<f8').tobytes()).hexdigest())


def status_hash(s):
    return sha256(json.dumps(s,sort_keys=True,allow_nan=False,separators=(',',':')).encode()).hexdigest()


def validate_pair(row,packet):
    scan,base,lidar,origin,bracket=packet
    require(time_ns(scan)==row['ns'] and sha256(scan.data).hexdigest()==row['payload_sha256'] and
            tuple(row['bracket'])==bracket and np.allclose(base[:3,3],row['base_xyz'],atol=1.e-9,rtol=0.) and
            np.allclose(lidar[:3,3],row['lidar_xyz'],atol=1.e-9,rtol=0.), 'input order or calibration drift')
    return scan


def archive_frame(folder,n,raw,ns):
    msg={k:deserialize_message(raw[k],v) for k,v in TYPES.items()}
    require(all(stamp(k,v)==ns for k,v in msg.items()),'mixed timestamp')
    status=json.loads(msg['navigation_status'].data)
    require(status['version']==n and status['prior_cells']==0 and status['status']!='input_rejected' and
            status['plan_ns']==status['map_ns']==ns,'invalid output')
    parent=folder/'frames'/f'{n:04}'
    parent.mkdir()
    hashes={}
    for name,data in sorted(raw.items()):
        put(parent/(name+'.cdr'),data)
        hashes[name]=sha256(data).hexdigest()
    return dict(frame=n,ns=ns,state=status['status'],sha256=hashes,
                consumed=fingerprint(msg['ht'],msg['odom']),status_sha256=status_hash(status))


def receive_primary(f,seen,ns):
    while True:
        pos=f.tell()
        line=f.readline()
        if not line.endswith('\n'):
            f.seek(pos)
            break
        row=json.loads(line)
        topic=row['topic']
        require('error' not in row and topic not in ('goal_pose','execution_status'),'unexpected control or audit error')
        if topic not in PRIMARY:
            continue
        t=row['result']['stamp_ns'] if topic=='navigation_status' else row['stamp_ns']
        require(t==ns and topic not in seen,'primary wrong stamp or duplicate')
        seen.add(topic)


def listen(folder):
    check_run(folder)
    rows=inputs()
    rclpy.init(args=[])
    node=rclpy.create_node('october_archive')
    qos=QoSProfile(depth=8,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    current={}
    n=0
    def accept(name,data):
        require(n<N and name not in current,'duplicate or extra CDR')
        require(stamp(name,deserialize_message(data,TYPES[name]))==rows[n]['ns'],'wrong archive stamp')
        current[name]=data
    events=None
    try:
        with (folder/'frames.jsonl').open('x') as log:
            for name,typ in TYPES.items():
                node.create_subscription(typ,'/scout/'+name,lambda data,key=name:accept(key,data),qos,raw=True)
            print(json.dumps(dict(ready=True,frames=N)),flush=True)
            for n,row in enumerate(rows):
                deadline=monotonic_ns()+WAIT_NS
                ns=row['ns']
                while len(current)<len(TYPES):
                    rclpy.spin_once(node,timeout_sec=.05)
                    require(monotonic_ns()<deadline,'missing six-topic bundle')
                index=archive_frame(folder,n+1,current,ns)
                current.clear()
                seen=set()
                file=folder/'replay.jsonl'
                done=f'{n+1:04}.json'
                while True:
                    if events is None and file.exists():
                        events=file.open()
                    if events is not None:
                        receive_primary(events,seen,ns)
                    if (len(seen)==len(PRIMARY) and (folder/'consumer'/done).is_file()
                            and (folder/'producer'/done).is_file()):
                        break
                    require(monotonic_ns()<deadline,'incomplete primary or producer/consumer receipt')
                    sleep(.003)
                consumer=read(folder/'consumer'/done)
                producer=read(folder/'producer'/done)
                require(producer['ns']==consumer['ns']==ns and index['consumed']==consumer['consumed'] and
                        index['status_sha256']==producer['status_sha256'],'wrong inputs at consumer or ACK')
                index['primary_topics']=sorted(seen)
                index['archived_ns']=monotonic_ns()
                log.write(json.dumps(index,allow_nan=False)+'\n')
                log.flush()
                atomic(folder/'released'/done,dict(frame=n+1,ns=ns,ready_ns=monotonic_ns()))
                if (n+1)%20==0 or n+1==N:
                    print(json.dumps(dict(frame=n+1,stamp=ns)),flush=True)
    finally:
        if events is not None:
            events.close()
        node.destroy_node()
        rclpy.try_shutdown()


def primary_status(row,msg,authorized,locked):
    status=json.loads(msg['navigation_status'].data)
    actions=json.loads(msg['actions'].data)
    require(status['version']==row['frame'] and status['status']==row['state'] and
            status['stamp_ns']==status['map_ns']==status['plan_ns']==row['ns'] and
            status['prior_cells']==0 and status['status']!='input_rejected' and
            status['search_profile']=='baseline','invalid version or prior')
    require(set(actions)=={'stamp_ns','plan_ns','version','ok','word'} and
            all(status[k]==v for k,v in actions.items()),'authorization mismatch')
    require(status['ok']==bool(msg['path'].poses)==authorized and
            status['path_poses']==len(msg['path'].poses),'path authorization mismatch')
    if not authorized:
        require(not actions['word'] and not msg['global_path'].poses,'unapproved path payload')
    if status['auto_locked']:
        require(status['target'] is not None,'no locked goal')
        if locked is None:
            require(status['ok'],'first goal was never verified')
            locked=status['target']
        require(locked==status['target']==status['requested_goal'],'automatic goal changed')
    else:
        require(locked is None and not status['ok'],'non-automatic plan or released goal')
    return status,locked


def timing(p,c,receipt):
    ns=p['ns']
    require(ns==c['ns']==receipt['ns'],'timing order')
    times=[p['release_ns'],p['gpu_enter_ns'],p['gpu_return_ns'],c['paired_ns'],c['ingest_ns'],
           c['ingested_ns'],c['plan_start_ns'],c['decision_ns'],p['ack_ns'],receipt['ready_ns']]
    require(times==sorted(times) and all(x>0 for x in times),'negative timing interval')
    ms=lambda a,b:(b-a)/1.e6
    m=p['gpu']
    require(m['ns']==ns and 0<=m['map_ms'] and 0<=m['ht_ms'] and m['pipeline_ms']>=0,'GPU metrics')
    return dict(release_to_decision=ms(times[0],times[7]),release_to_ack=ms(times[0],times[8]),
                release_to_pair=ms(times[0],times[3]),pair_to_decision=ms(times[3],times[7]),
                ingest_wall=ms(times[4],times[5]),plan_wall=ms(times[6],times[7]),
                step_host_wall=ms(times[1],times[2]),
                decision_to_ack=ms(times[7],times[8]),after_ack_to_archive=ms(times[8],times[9]),
                cuda_map=m['map_ms'],cuda_ht=m['ht_ms'],gpu_pipeline_wall=m['pipeline_ms'])


def bind_file(path,payload):
    if path.exists():
        require(path.read_bytes()==payload,'different sealed result '+path.name)
    else:
        put(path,payload)


def verify(folder):
    check_run(folder)
    checked=runpy.run_path(str(FROZEN/'tools/check_replay.py'))['check'](
        folder/'replay.jsonl',folder/'replay.log',N)
    require(checked==read(folder/'summary.json') and not checked['goal_inputs'] and not checked['additional_plans'],
            'primary audit mismatch')
    rows=[json.loads(x) for x in (folder/'frames.jsonl').read_text().splitlines()]
    require(len(rows)==N,'incomplete ledger')
    events=[json.loads(line) for line in (folder/'replay.jsonl').read_text().splitlines()]
    require(not any(r['topic'] in ('execution_status','goal_pose') for r in events),'external input')
    primary=[a['result'] for a in events if a['topic']=='navigation_status']
    for name in PRIMARY:
        group=[a for a in events if a['topic']==name]
        require([(a['result'] if name=='navigation_status' else a)['stamp_ns'] for a in group]
                ==[r['ns'] for r in rows],'incomplete primary '+name)
    raw_times=[]
    receipts={}
    for kind in ('producer','consumer','released'):
        files=sorted((folder/kind).iterdir())
        require([p.name for p in files]==[f'{n:04}.json' for n in range(1,N+1)],'receipt count '+kind)
        receipts[kind]=[digest(p) for p in files]
    require(len(list((folder/'frames').glob('*/*.cdr')))==N*len(TYPES),'wrong CDR count')
    times=[]
    locked=None
    lock_version=None
    states=Counter()
    last_ready=0
    expected=inputs()
    for n,(row,ref,observed,packet) in enumerate(zip(rows,expected,primary,source.frames(),strict=True),1):
        require(row['frame']==n and row['ns']==ref['ns'],'time or order mismatch')
        validate_pair(ref,packet)
        msgs=read_frame(folder,row)
        key=f'{n:04}.json'
        p,c,r=(read(folder/name/key) for name in ('producer','consumer','released'))
        require(p['frame']==c['frame']==r['frame']==n and last_ready<=p['release_ns'],'missing barrier')
        require(c['consumed']==row['consumed']==fingerprint(msgs['ht'],msgs['odom']),'changed navigation input')
        status,locked=primary_status(row,msgs,c['authorized'],locked)
        if locked is not None and lock_version is None:
            lock_version=n
        require(status==observed and status_hash(status)==p['status_sha256']==row['status_sha256'] and
                status['word']==c['word'] and status['status']==c['status'],'action result mismatch')
        require(status['stamp_ns']==c['ns']==p['ns']==r['ns'] and
                set(row['primary_topics'])==set(PRIMARY) and p['input_sha256']==ref['payload_sha256'],'loss')
        pose=msgs['odom'].pose.pose
        require(np.allclose(matrix(pose.orientation,pose.position),packet[1],rtol=0,atol=1.e-9)
                and np.allclose(xytheta(pose),status['measured_pose'][:3],rtol=0,atol=1.e-9),'odometry')
        g=decode_grid(msgs['ht'])
        require(np.array_equal(np.isfinite(g['s']),np.broadcast_to(g['me']&g['v']&~g['ob'],g['s'].shape))
                and not (g['hard']&~g['ob']).any() and not (g['fresh']&~g['me']).any(),'HT mask')
        t=timing(p,c,r)
        times.append(t)
        last_ready=r['ready_ns']
        require(p['ack_ns']<=row['archived_ns']<=r['ready_ns'],'archive order')
        raw_times.append(json.dumps(dict(frame=n,ns=row['ns'],ms=t),allow_nan=False)+'\n')
        states[status['status']]+=1
    device=read(folder/'device.json')
    require(device['weight_sha256']==WEIGHT and device['model_sha256']==MODEL and device['device'],'GPU identity')
    scores={k:np.percentile([t[k] for t in times],[0,50,95,100]).tolist() for k in times[0]}
    bind_file(folder/'timings.jsonl',''.join(raw_times).encode())
    bind_file(folder/'receipts.json',(json.dumps(receipts,indent=2)+'\n').encode())
    files=['frames.jsonl','manifest.json','replay.log','replay.jsonl','timings.jsonl','device.json','command.txt',
           'summary.json','receipts.json','listener.log','listener.err']
    result=dict(frames=N,raw_cdr=N*len(TYPES),states=states,locked_goal=locked,lock_version=lock_version,
                timing_ms_min_median_p95_max=scores,sha256={k:digest(folder/k) for k in files},
                scope='Fixed real path. No controller. Monotonic release excludes input I/O, pacing and prior archive wait.')
    bind_file(folder/'sealed.json',(json.dumps(result,indent=2,allow_nan=False)+'\n').encode())
    return result


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('verb',choices=('preflight','prepare','listen','verify'))
    parser.add_argument('folder',type=Path,nargs='?')
    a=parser.parse_args()
    if a.verb=='prepare':
        print(make_run())
    elif a.verb=='listen':
        listen(a.folder)
    else:
        print(json.dumps(preflight() if a.verb=='preflight' else verify(a.folder),indent=2,allow_nan=False))
