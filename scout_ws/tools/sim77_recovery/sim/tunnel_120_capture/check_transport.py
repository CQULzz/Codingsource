"""Drive the staged controller's callbacks with actual stored Path and verdicts.

No rclpy.init, Node, publishers, GPU, synthetic observations, or simulated sensor
model. The transport boundary only compares candidate commands with the command
and measured result that already exist in an immutable Tunnel recording.
"""
import json
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Obj
from collections import defaultdict
import sys

from rclpy.serialization import deserialize_message
from nav_msgs.msg import Path as Route, Odometry
from std_msgs.msg import String
import stage
from budget import Budget, TICK, save_once, file_hash

HERE=Path(__file__).resolve().parent
SAMPLE=HERE.parent/'tunnel_explorewirecmu01'
sys.path.insert(0,str(HERE.parent/'tunnel_120_design'))
from archive_stream import from_bag

module={'__name__':'controller_in_memory'}
program=stage.render(HERE.parents[2]/'src/scout_sim/scripts/execute_path.py')
exec(compile(program,'stage.py:render','exec'),module)
Original=module['Execution']
ns=module['ns']
planar=module['planar']
next_motion=module['next_motion']


def load():
    frames=defaultdict(dict)
    for _,topic,_,raw in from_bag(SAMPLE/'observations/observations_0.db3'):
        kind={'/scout/navigation_status':String,'/scout/odom':Odometry,'/scout/path':Route}.get(topic)
        if kind is None:
            continue
        obj=deserialize_message(raw,kind)
        t=ns(obj.header.stamp) if kind is not String else json.loads(obj.data)['stamp_ns']
        frames[t][topic.split('/')[-1]]=obj
    return frames,list(map(json.loads,(SAMPLE/'trajectory.jsonl').open()))


class Transport:
    # Borrow only handlers used on retained paths and statuses. Never construct a node.
    on_path=Original.on_path
    on_nav=Original.on_nav
    clear=Original.clear
    report=Original.report
    def __init__(self,folder,frames,track):
        self.scene='tunnel'
        self.trace=(folder/'trajectory.jsonl').open('x')
        self.trace_status=self.sync=True
        self.step=Obj(topic_name=self.session+'/planar_trajectory')
        self.speed,self.turn_rate,self.step_period,self.nav_timeout,self.feedback_timeout=.6,1.2,.1,120.,3.
        self.max_path_age=3.
        self.plan=self.ok=self.pose=self.entity_pose=None
        self.route,self.index,self.path_time=[],0,-1
        self.measured=self.clock_ns=0
        self.state,self.reason='idle','awaiting_path'
        self.ack=-1
        self.status_pub=Obj(publish=lambda data:None)
        self.archive,self.track=frames,track
        self.commands=[]
        self.messages=[]
        self.counterfactual=0
    def get_namespace(self):
        return self.session
    def count_publishers(self,_):
        return 1
    def matched(self):
        return True
    def pipeline_ready(self):
        return True
    def get_subscriptions_info_by_topic(self,k):
        return [Obj(node_name='scout_study_recorder')]
    def physical(self,t):
        assert t==self.measured
        if t:
            return self.archive[t]['odom'].pose.pose
    def move(self,distance,angle):
        t=self.measured+TICK
        old=self.track[t//TICK-1]
        assert (old['stamp_ns'],old['signed_m'],old['turn_rad'])==(t,distance,angle)
        assert old['source_plan_ns']==self.path_time and old['nav_ack_ns']==self.ack
        assert old['state']==self.state and old['reason']==self.reason
        self.commands.append((distance,angle))
        self.measured=self.clock_ns=t
        self.pose=self.entity_pose=planar(self.physical(t))
        assert tuple(old['odom_xyyaw'])==self.pose
        self.trace.write(json.dumps(old)+'\n')
        self.report()
    def wait(self,test,seconds,label):
        if test():
            return
        if 'archive confirmation' in label:
            # Local component handshake. It is not a real or accepted trial seal.
            terminal=self.folder/'terminal.json'
            row=json.loads(terminal.read_bytes())
            assert row['locked'] and row['motion_issued'] is False
            assert row['source_status']==json.loads(self.archive[self.measured]['navigation_status'].data)
            save_once(self.folder/'seal.json',dict(session=self.session,
                complete=True,terminal_sha256=file_hash(terminal),trajectory_sha256=file_hash(Path(self.trace.name)),
                scope='offline temporary test handshake only'))
        else:
            data=self.archive[self.measured]
            if not all(k in data for k in ['path','navigation_status']):
                raise TimeoutError('no next matched command in legacy recording')
            # Alternate orders to check independent DDS delivery without changing either input.
            a,b=(self.on_path,data['path']),(self.on_nav,data['navigation_status'])
            for callback,msg in ([a,b] if self.measured//TICK%2 else [b,a]):
                callback(msg)
        assert test(),label


def exercise(count,frames,rows):
    import os
    os.environ['SCOUT_SIM_OBSERVATION_LIMIT']=str(count)
    with TemporaryDirectory(dir='/tmp/scout77dev') as d:
        class C(module['bounded'](Transport,next_motion,planar,ns,Obj(ok=lambda:True))):
            def __init__(self):
                # No wall clock delay is necessary in this offline, sequential unit test.
                self.gate=Budget(count)
                self.session='offline-only'
                self.path_msg=self.status_raw=None
                self.folder=Path(d)
                Transport.__init__(self,self.folder,frames,rows)
                self.outgoing=(self.folder/'published_feedback.jsonl').open('x')
                self.step_period=0.
        unit=C()
        timeout=None
        try:
            unit.run()
        except TimeoutError as exc:
            timeout=str(exc)
        finally:
            unit.trace.close()
            unit.outgoing.close()
        assert len(unit.commands)==count and unit.gate.locked and unit.gate.published==unit.gate.frames==count
        feedback=list(map(json.loads,(unit.folder/'published_feedback.jsonl').open()))
        tail=[r for r in feedback if r['stamp_ns']==count*TICK]
        assert len(tail)==1 and tail[0]['path_stamp_ns']==tail[0]['nav_ack_ns']==(count-1)*TICK
        ok=(unit.folder/'closed.json').is_file()
        assert ok==(count==61) and (timeout is not None)==(count==62)
        assert (unit.folder/'terminal.json').is_file()==ok
        try:
            unit.move(0.,0.)
        except RuntimeError:
            pass
        else:
            raise AssertionError('extra step')
        assert len(unit.commands)==count
        return dict(readbacks=count,matched_existing_body_commands=count-1,terminal_observation_reports=len(tail),
            new_terminal_actions=0,closed_test_handshake=ok,missing_terminal=timeout,
            existing_arrivals=sum(q['state']=='reached' for q in rows[:count]),extra_zero_step_blocked=True)


if __name__=='__main__':
    frames,track=load()
    print(json.dumps(dict(scope='Transport boundary test only. Existing Tunnel data with alternating callback order. No DDS or trial.',
        staged_sha256=sha256(program).hexdigest(),checks=[exercise(i,frames,track) for i in (61,62)]),indent=2))
