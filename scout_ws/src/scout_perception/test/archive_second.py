"""Receive unmodified ROS 2 payloads from the preselected second recording on loopback."""
from argparse import ArgumentParser
from hashlib import sha256
from time import monotonic
import json
import os
from pathlib import Path
import shutil
import tempfile
from collections import Counter

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path as NavPath
from std_msgs.msg import String
from rclpy.serialization import serialize_message, deserialize_message
from rclpy.qos import DurabilityPolicy, QoSProfile
import rclpy
import numpy as np
from scout_navigation.messages import stamp_ns, decode_grid, xytheta
from scout_perception.bag import frames, time_ns, matrix
from scout_perception.runtime import RAW, WEIGHTS
from scout_perception.upstream import WEIGHT, MODEL, PINS

ROOT=Path('/mnt/data/scout_research_20261219')
FROZEN=Path('evidence/perception/frozen_86_03e7c3b')
REF=Path('evidence/perception/real_second_full.vX2DyW3E')
BAG=RAW/'rosbag2_2026_09_01-16_38_58'
N=667
TYPES=dict(ht=GridMap,odom=Odometry,path=NavPath,global_path=NavPath,navigation_status=String,actions=String)


def require(ok,why):
    if not ok:
        raise ValueError(why)


def digest(f):
    return sha256(f.read_bytes()).hexdigest()


def put(f,content):
    with f.open('xb') as out:
        out.write(content)


def save(f,data):
    put(f,(json.dumps(data,indent=2,allow_nan=False)+'\n').encode())


def reference():
    log=json.loads((REF/'completed.json').read_text())
    require(log['same_stamp_acks']==N and not log['source_drift'],'old reference incomplete')
    for k,v in log['raw_transcript_sha256'].items():
        require(digest(REF/k)==v,k)
    head,*rows=map(json.loads,(REF/'capture.jsonl').read_text().splitlines())
    require(len(rows)==N==head['count'],'source budget')
    return rows


def sources():
    old=json.loads((REF/'sources.json').read_text())
    hashes={k:digest(FROZEN/k) for k in old}
    for key in ('src/scout_perception/scout_perception/mapper.json',):
        hashes[key]=digest(FROZEN/key)
    for package in ('scout_perception','scout_navigation','scout_bringup','scout_exploration'):
        lib=FROZEN/'install'/package/'lib'
        for p in sorted(lib.rglob('*')):
            if p.is_file() and (p.suffix in ('.py','.json') or p.name in ('audit','planner','perception')):
                hashes[str(p.relative_to(FROZEN))]=digest(p)
    for p in sorted(Path('src/scout_perception/test').glob('archive_second*')):
        if p.is_file():
            hashes[str(p)]=digest(p)
    return hashes


def guard(folder):
    require(folder==folder.resolve(strict=True) and folder.parent==ROOT and
        folder.name.startswith('real86.') and folder.is_dir() and folder.stat().st_uid==os.getuid(),
        'wrong archive path')
    require(os.getenv('ROS_DOMAIN_ID')=='86' and os.getenv('ROS_LOCALHOST_ONLY')=='1'
        and not os.getenv('ROS_DISCOVERY_SERVER'),'loopback domain 86 required')


def preflight():
    require(ROOT.resolve(strict=True)==ROOT and ROOT.stat().st_uid==os.getuid() and
            ROOT.stat().st_dev!=Path('/').stat().st_dev,'expected approved local data disk')
    free=shutil.disk_usage(ROOT).free
    require(free>4*2**30,'need 4 GiB free')
    old=reference()
    pre=json.loads((REF/'preflight.json').read_text())
    row=next(r for r in pre['candidates'] if r['folder']==str(BAG))
    require(pre['selected']==str(BAG) and row['clouds_bracketed_by_stamp']==N and
            row['metadata_sha256']==digest(BAG/'metadata.yaml'),'recording selection')
    for n,v in PINS.items():
        require(digest(RAW/n)==v,n)
    require(digest(WEIGHTS)==WEIGHT,'weight identity')
    old_sources=json.loads((REF/'sources.json').read_text())
    now=sources()
    require(len(old_sources)==38 and all(v==now[k] for k,v in old_sources.items()),'frozen runtime drift')
    cache=Path('evidence/perception').resolve(strict=True)
    source_runtime={}
    import importlib.util
    from ament_index_python.packages import get_package_prefix
    for package in ('scout_perception','scout_navigation','scout_bringup'):
        spec=importlib.util.find_spec(package)
        root=Path(spec.origin).resolve(strict=True).parent
        prefix=(FROZEN/'install'/package).resolve(strict=True)
        require(root.is_relative_to(prefix) and Path(get_package_prefix(package)).resolve()==prefix,
                'the frozen installation must be sourced '+package)
        found={k:digest(root/Path(k).name) for k in now if k.startswith(f'src/{package}/{package}/')}
        require(all(v==now[k] for k,v in found.items()),'installed runtime drift '+package)
        source_runtime[package]=dict(root=str(root),checked=len(found))
    return dict(root=str(ROOT),available_bytes=free,reserved_min_free_before_start=4*2**30,
        runtime=source_runtime,cache=str(cache),frozen=str(FROZEN),old_source_count=len(old_sources),
        git_versions=dict(drivers='03e7c3b5ccc7b09fa898b2bf75c70bbe15215bfd',
             bringup='b29fb546f1ff289c9562d6fc24ab80f0026f63a6',
             primary_tools='0159d3fc84a4d744508586d1fed3e179ba1db2ce'),
        bag=str(BAG),weight_sha256=WEIGHT,model_sha256=MODEL,mapper_sources=PINS,
        reference=str(REF),reference_sha256=digest(REF/'capture.jsonl'),first_ns=old[0]['ns'],
        last_ns=old[-1]['ns'],frames=N,metadata_sha256=row['metadata_sha256'],
        profile=dict(domain=86,local_only=True,sync_nav=True,mode='navigation',sim_prior=False,
          goal='auto',search_profile='baseline',update_profile='full',variance_profile='t119',
          terrain_profile='flat',rate=1.,max_frames=0,rviz=False,hold=False,step=False),
        source_sha256=now,types={k:c.__name__ for k,c in TYPES.items()})


def prepare():
    p=preflight()
    folder=Path(tempfile.mkdtemp(prefix='real86.',dir=ROOT))
    guard(folder)
    for k in ('frames','detail','roslog'):
        (folder/k).mkdir()
    save(folder/'manifest.json',p)
    print(folder)


def read_frame(folder,row):
    """Verify and decode one six-topic bundle. All original fields remain available."""
    parent=Path(folder)/'frames'/f"{row['frame']:04}"
    out={}
    for name,cls in TYPES.items():
        data=(parent/(name+'.cdr')).read_bytes()
        require(sha256(data).hexdigest()==row['sha256'][name],'corrupt ROS frame '+name)
        out[name]=deserialize_message(data,cls)
        require(stamp(name,out[name])==row['ns'],'wrong time '+name)
    return out


def stamp(name,msg):
    if name in ('navigation_status','actions'):
        return json.loads(msg.data)['stamp_ns']
    require(msg.header.frame_id=='map','unexpected frame '+name)
    return stamp_ns(msg.header)


def listen(folder):
    guard(folder)
    old=reference()
    pending={}
    latest=-1
    count=0
    last_change=monotonic()
    def capture(key,raw):
        nonlocal latest,count,last_change
        msg=deserialize_message(raw,TYPES[key])
        t=stamp(key,msg)
        group=pending.setdefault(t,{})
        require(t>latest and key not in group and len(pending)<=8,'duplicate, late or incomplete topic')
        group[key]=raw
        while pending and len(pending[min(pending)])==len(TYPES):
            t=min(pending)
            payload=pending.pop(t)
            n=count+1
            require(t==old[count]['ns'],'not a contiguous replay')
            s=json.loads(deserialize_message(payload['navigation_status'],String).data)
            require(s['version']==n and s['prior_cells']==0 and s['status']!='input_rejected','invalid planner result')
            parent=folder/'frames'/f'{n:04}'
            parent.mkdir()
            hashes={}
            for name,data in sorted(payload.items()):
                put(parent/(name+'.cdr'),data)
                hashes[name]=sha256(data).hexdigest()
            hashes['detail']=digest(folder/'detail'/f'{n:04}.npz')
            record=dict(frame=n,ns=t,state=s['status'],sha256=hashes)
            ledger.write(json.dumps(record)+'\n')
            ledger.flush()
            count=n
            latest=t
            last_change=monotonic()
            if n%20==0 or n==N:
                print(json.dumps(dict(frame=n,stamp=t)),flush=True)
    rclpy.init(args=[])
    node=rclpy.create_node('scout_complete_archive')
    qos=QoSProfile(depth=8,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    try:
        with (folder/'frames.jsonl').open('x') as ledger:
            for name,cls in TYPES.items():
                node.create_subscription(cls,'/scout/'+name,lambda msg,k=name:capture(k,msg),qos,raw=True)
            print(json.dumps(dict(ready=True,frames=N)),flush=True)
            while count<N:
                rclpy.spin_once(node,timeout_sec=.25)
                require(monotonic()-last_change<150,'timed out waiting for all six topics')
            require(not pending,'unpaired trailing messages')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def verify(folder):
    manifest=json.loads((folder/'manifest.json').read_text())
    old=reference()
    old_sources=json.loads((REF/'independent.json').read_text())['source_sha256']
    rows=list(map(json.loads,(folder/'frames.jsonl').read_text().splitlines()))
    require(len(rows)==len(old)==N,'missing archive entries')
    require(not json.loads((folder/'sealed.json').read_text())['source_drift'],'runtime changed during capture')
    require(manifest['reference_sha256']==digest(REF/'capture.jsonl') and
            manifest['bag']==str(BAG) and digest(BAG/'metadata.yaml')==manifest['metadata_sha256'],'changed inputs')
    primary=[e['result'] for l in (folder/'replay.jsonl').read_text().splitlines()
             if (e:=json.loads(l))['topic']=='navigation_status']
    prior=[e['result'] for l in (REF/'replay.jsonl').read_text().splitlines()
             if (e:=json.loads(l))['topic']=='navigation_status']
    raw_diffs=[]
    canonical_diffs=[]
    decisions=[]
    totals=Counter()
    state=Counter()
    for n,(row,ref,live,first,packet) in enumerate(zip(rows,old,primary,prior,frames(BAG),strict=True),1):
        msg=read_frame(folder,row)
        s=json.loads(msg['navigation_status'].data)
        actions=json.loads(msg['actions'].data)
        scan,base,lidar,origin,span=packet
        require(time_ns(scan)==row['ns']==ref['ns']==live['stamp_ns'] and
            sha256(scan.data).hexdigest()==old_sources[str(n)] and span[0]<=row['ns']<=span[1],
            'recording changed')
        require(s==live and n==s['version']==row['frame'] and all(s[k]==v for k,v in actions.items())
                and s['status']==row['state'] and s['prior_cells']==0,'status/receipt mismatch')
        require(len(msg['path'].poses)==s['path_poses'] and s['ok']==bool(msg['path'].poses),'path size')
        pose=msg['odom'].pose.pose
        require(np.allclose(matrix(pose.orientation,pose.position),base,atol=1.e-9,rtol=0.)
            and np.allclose(xytheta(pose),s['measured_pose'][:3],atol=1.e-9,rtol=0.),'odom')
        if row['sha256']['ht']!=ref['sha256']:
            raw_diffs.append(n)
        if sha256(serialize_message(msg['ht'])).hexdigest()!=ref['sha256']:
            canonical_diffs.append(n)
        keys=('status','why','auto_locked','requested_goal','path_poses','word','path_m','measured_pose')
        if any(s.get(k)!=first.get(k) for k in keys):
            decisions.append(n)
        p=decode_grid(msg['ht'])
        require(np.array_equal(np.isfinite(p['s']),np.broadcast_to(p['me']&p['v']&~p['ob'],p['s'].shape))
                and not (p['hard']&~p['ob']).any() and not (p['fresh']&~p['me']).any(),'wire masks')
        detail=folder/'detail'/f'{n:04}.npz'
        require(digest(detail)==row['sha256']['detail'],'detail checksum')
        with np.load(detail,allow_pickle=False) as data:
            require(int(data['ns'])==row['ns'] and np.allclose(base,data['base'],atol=1.e-9,rtol=0.) and
                    np.allclose(lidar,data['lidar'],atol=1.e-9,rtol=0.) and
                    np.array_equal(data['anchor'],np.rint(np.asarray(p['xy'][:2])/.04).astype(int)),'detail alignment')
            require(np.array_equal(np.isfinite(data['ground'][25:-25,25:-25]),p['me']|p['hard']),'filtered ground')
            bins=data['bins']
            require(bins.shape==data['world'].shape and bins.shape[1]==3 and
                    np.all(bins[:,2]<=bins[:,1]),'raw metadata')
            totals.update(filtered=len(bins),valid=int(bins[:,1].sum()),in_map=int(bins[:,2].sum()),
                          fresh=int(p['fresh'].sum()),hard=int(p['hard'].sum()))
            if n in (198,199):
                require(data['input'].shape==(291,291) and np.isfinite(data['input']).all() and
                    np.array_equal(data['valid'],p['v']) and
                    np.array_equal(data['direct'][25:-25,25:-25],p['me']) and
                    np.array_equal(data['elevation'][25:-25,25:-25],p['h'],equal_nan=True),'HT diagnostic')
        state[s['status']]+=1
    return dict(frames=N,raw_bytes_different=raw_diffs,canonical_ht_different=canonical_diffs,
        changed_decisions=decisions,counts=dict(totals),states=dict(state),index_sha256=digest(folder/'frames.jsonl'),
        config_sha256=digest(folder/'manifest.json'),scope='CDR preserved, original fixed trajectory. No controller.')


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('verb',choices=['preflight','prepare','listen','verify','seal'])
    parser.add_argument('folder',nargs='?',type=Path)
    a=parser.parse_args()
    if a.verb=='prepare':
        prepare()
    elif a.verb=='seal':
        before=json.loads((a.folder/'manifest.json').read_text())['source_sha256']
        after=sources()
        diff=[k for k in sorted(before.keys()|after.keys()) if before.get(k)!=after.get(k)]
        print(json.dumps(dict(sha256=after,source_drift=diff),indent=2))
        require(not diff,'source drift')
    elif a.verb=='listen':
        listen(a.folder)
    else:
        print(json.dumps(preflight() if a.verb=='preflight' else verify(a.folder),indent=2,allow_nan=False))
