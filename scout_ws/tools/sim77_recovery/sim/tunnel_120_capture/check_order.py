"""Exercise a study-only planner on an old Tunnel bag. No publisher, node, sensor or new mission."""
from collections import defaultdict
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import sys
from trial_order import Journal,verify_chain,state
from stage_planner import render
from budget import TICK
from rclpy.serialization import deserialize_message,serialize_message
from nav_msgs.msg import Odometry, Path as Route
from grid_map_msgs.msg import GridMap
from std_msgs.msg import String
from scout_navigation.messages import decode_grid,xytheta
from scout_navigation.engine import Engine

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'tunnel_120_design'))
from archive_stream import from_bag
SAMPLE=HERE.parent/'tunnel_explorewirecmu01'
PATH=SAMPLE/'observations/observations_0.db3'
POLICIES=['rate_path_ticks','approx_path_ticks','pair_path_ticks','frontier_nearest_ticks']


def check(n,policy):
    # Use each real measurement only. The first 21 historical commands must match
    # before using the old post-action feedback in this new-policy component test.
    rows=list(map(json.loads,(SAMPLE/'trajectory.jsonl').open()))
    records=defaultdict(dict)
    feedback=defaultdict(list)
    for i,topic,recv,b in from_bag(PATH):
        if topic=='/scout/execution_status':
            m=deserialize_message(b,String)
            item=json.loads(m.data)
            feedback[item['path_stamp_ns']].append((m.data,item))
        elif topic in ('/scout/ht','/scout/odom','/scout/path'):
            kind={'/scout/ht':GridMap,'/scout/odom':Odometry,'/scout/path':Route}[topic]
            msg=deserialize_message(b,kind)
            t=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            assert b==serialize_message(msg)
            if t<=n*TICK:
                records[t][topic]=(msg,sha256(b).hexdigest())
    # This simulates a possible order for testing the logger. It does not
    # attribute the sidecar's scheduling to the original historical planner.
    reports=[]
    outbound=[]
    frames={}
    exact=0
    e=Engine(mode='exploration',policy=policy,sim_prior=True)
    with TemporaryDirectory(dir='/tmp/scout77dev') as tmp:
        dst=Path(tmp)/'order.jsonl'
        journal=Journal(dst)
        for i in range(1,n+1):
            t=i*TICK
            for raw,event in feedback[-1 if i==1 else t-TICK]:
                before=state(e)
                accept=e.feedback(event['state'],event['path_stamp_ns'],event.get('source_version'))
                journal.execution(e,raw,before,accept)
                outbound.append(event)
            src=records[t]
            od,ht=src['/scout/odom'][0],src['/scout/ht'][0]
            frames[str(t)]={key:dict(sha256=v[1]) for key,v in src.items()}
            v=od.twist.twist.linear.x
            gear=(1 if v>0 else -1) if abs(v)>.025 else None
            journal.join(e,t,ht,od)
            e.ingest(decode_grid(ht),xytheta(od.pose.pose),gear=gear)
            r=e.plan()
            r.update(plan_ns=t,map_ns=t)
            e.issued_ns,e.issued_version=t,e.mission.version
            journal.issued(e,r)
            reports.append(json.loads(json.dumps(r,allow_nan=False)))
            route=src['/scout/path'][0]
            from math import dist
            same=len(e.path)==len(route.poses) and all(dist(a,xytheta(b.pose))<1.e-6 for a,b in zip(e.path,route.poses))
            exact+=int(same)
            if not same:
                break
        close=journal.close()
        bound=verify_chain(dst,len(reports),policy,frames,reports,outbound)
        assert all(bound[k]==v for k,v in close.items())
        data=dst.read_bytes().splitlines(keepends=True)
        # Truncation at a clean event boundary also has to be caught.
        missing=Path(tmp)/'missing.jsonl'
        missing.write_bytes(b''.join(data[:-2]))
        try:
            verify_chain(missing,len(reports),policy,frames,reports,outbound)
        except ValueError:
            pass
        else:
            raise AssertionError('truncated chain accepted')
        decision=[json.loads(b)['version'] for b in data if json.loads(b)['kind']=='issued' and json.loads(b)['fresh']]
        return dict(policy=policy,validated_order_events=bound['events'],versions=bound['versions'],
              historical_paths_equal=exact,matched_through_v=exact,first_different_path=len(reports) if exact<len(reports) else None,
              decision_versions=decision,consumed_control_events=bound['feedback'],truncation_detected=True)


if __name__=='__main__':
    print(json.dumps(dict(scope='Offline reconstruction of a possible callback order from a legacy Tunnel bag. Stop at first changed path. No simulation rollout or cross-policy scoring.',
        source=str(PATH),staged_node_sha256=sha256(render(HERE.parents[2]/'src/scout_navigation/scout_navigation/node.py')).hexdigest(),
        runs=[check(22,arm) for arm in POLICIES]),indent=2))
