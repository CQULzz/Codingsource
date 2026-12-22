"""Process-local input and timing taps around the two unmodified frozen ROS nodes."""
import json
import os
from pathlib import Path
import sys
from time import monotonic_ns, sleep

import october_replay as ctl
from october_replay import require, atomic, read, WAIT_NS, source, stamp_ns

# An audit subscription to a single large grid is not sufficient evidence of delivery.
# Wait for all expected graph endpoints before the first scan. Subsequent releases
# depend on actual receipt by BOTH recorders and the navigation engine.
AUDIT='scout_audit'
ARCHIVE='october_archive'
PLANNER='scout_planner'
PRODUCER='scout_perception'
SUBSCRIBERS={
    'ht':{AUDIT,ARCHIVE,PLANNER}, 'odom':{AUDIT,ARCHIVE,PLANNER},
    'navigation_status':{AUDIT,ARCHIVE,PRODUCER}, 'actions':{ARCHIVE},
    'path':{AUDIT,ARCHIVE}, 'global_path':{AUDIT,ARCHIVE},
    'untraversed':{AUDIT}, 'points':{AUDIT}, 'elevation':{AUDIT},
}


def graph_ready(node):
    for name,expected in SUBSCRIBERS.items():
        topic='/scout/'+name
        readers=[x.node_name for x in node.get_subscriptions_info_by_topic(topic)]
        writers=[x.node_name for x in node.get_publishers_info_by_topic(topic)]
        if sorted(readers)!=sorted(expected) or writers!=[PRODUCER if name in
                ('ht','odom','points','elevation') else PLANNER]:
            return False
        if name in ('ht','odom','points','elevation') and getattr(node,name).get_subscription_count()!=len(expected):
            return False
    return not (node.count_publishers('/goal_pose') or node.count_publishers('/scout/execution_status'))


def planner(folder,rows):
    from scout_navigation import node
    original=node.Planner

    class LoggedPlanner(original):
        def __init__(self):
            super().__init__()
            require(not self.sim and self.frame=='map' and not self.e.sim_prior and self.e.goal=='auto' and
                    self.e.mode=='navigation' and self.e.policy=='pair','planner configuration')
            self.index=0
            ingest,plan=self.e.ingest,self.e.plan

            def measured_ingest(*args,**kwargs):
                self.page['ingest_ns']=monotonic_ns()
                value=ingest(*args,**kwargs)
                self.page['ingested_ns']=monotonic_ns()
                require(self.e.mission.ns==self.page['ns'] and self.e.mission.version==self.page['frame']
                        and not self.e.mission.prior,'navigation input not consumed')
                return value

            def measured_plan():
                self.page['plan_start_ns']=monotonic_ns()
                result=plan()
                self.page['decision_ns']=monotonic_ns()
                require(result['version']==self.page['frame'] and result['stamp_ns']==self.page['ns']
                        and result['prior_cells']==0,'wrong decision')
                self.page.update(authorized=result['ok'],word=result['word'],status=result['status'])
                return result

            self.e.ingest=measured_ingest
            self.e.plan=measured_plan

        def goal(self,msg):
            raise ValueError('external goal prohibited in this fixed auto replay')

        def join(self,msg,cache,limit):
            ns=stamp_ns(msg.header)
            require(self.index<len(rows) and ns==rows[self.index]['ns'] and ns not in cache,'extra or wrong input')
            other=self.odoms if cache is self.maps else self.maps
            if ns not in other:
                return super().join(msg,cache,limit)
            n=self.index+1
            self.page=dict(frame=n,ns=ns,paired_ns=monotonic_ns())
            grid,odom=(msg,other[ns]) if cache is self.maps else (other[ns],msg)
            super().join(msg,cache,limit)
            require(self.last==ns and 'decision_ns' in self.page and self.e.issued_ns==ns
                    and self.e.issued_version==n and not self.maps and not self.odoms,'planner did not publish')
            self.page['consumed']=ctl.fingerprint(grid,odom)
            atomic(folder/'consumer'/f'{n:04}.json',self.page)
            self.index=n

    node.Planner=LoggedPlanner
    try:
        node.main()
    finally:
        node.Planner=original


def producer(folder,rows):
    # Pipeline is imported only by the original Perception constructor in a scheduled run.
    from scout_perception import node
    original=node.Perception

    class LoggedPerception(original):
        def __init__(self):
            super().__init__()
            require(self.source=='bag' and self.bag_path==str(source.BAG) and self.rate==1. and not self.limit
                    and not self.step and not self.hold and self.sync_nav and not self.engine.simulation
                    and self.engine.terrain_profile=='flat' and self.engine.variance_profile=='t119','GPU configuration')
            require(self.engine.info['model_sha256']==ctl.MODEL and self.engine.info['weight_sha256']==ctl.WEIGHT,
                    'unexpected GPU model')
            atomic(folder/'device.json',self.engine.info)
            step=self.engine.step

            def measured_step(*args,**kwargs):
                self.page['gpu_enter_ns']=monotonic_ns()
                result=step(*args,**kwargs)
                self.page['gpu_return_ns']=monotonic_ns()
                self.page['gpu']=result[2].copy()
                return result

            self.engine.step=measured_step

        def wait_for(self,condition,label):
            end=monotonic_ns()+WAIT_NS
            def bounded():
                require(monotonic_ns()<end,'timeout '+label)
                return condition()
            return super().wait_for(bounded,label)

        def process(self,scan,base,lidar=None):
            self.page['release_ns']=monotonic_ns()
            return super().process(scan,base,lidar)

        def on_status(self,msg):
            ack_ns=monotonic_ns()
            super().on_status(msg)
            status=json.loads(msg.data)
            require(self.awaiting_ns is not None and self.ack==self.awaiting_ns==status['stamp_ns']==self.page['ns']
                    and status['version']==self.page['frame']==self.count and 'ack_ns' not in self.page,'wrong ACK')
            self.page.update(ack_ns=ack_ns,status_sha256=ctl.status_hash(status))

        def input_frames(self,bag_path):
            require(Path(bag_path)==source.BAG,'wrong input folder')
            for n,(row,packet) in enumerate(zip(rows,source.frames(bag_path),strict=True),1):
                ctl.validate_pair(row,packet)
                self.page=dict(frame=n,ns=row['ns'],input_sha256=row['payload_sha256'])
                yield packet
                require(self.count==n and self.ack==row['ns'] and 'ack_ns' in self.page,'no producer ACK')
                key=f'{n:04}.json'
                atomic(folder/'producer'/key,self.page)
                gate=folder/'released'/key
                deadline=monotonic_ns()+WAIT_NS
                while not gate.is_file():
                    require(node.rclpy.ok() and monotonic_ns()<deadline,'missing archive receipt '+key)
                    sleep(.003)
                receipt=read(gate)
                require(receipt['frame']==n and receipt['ns']==row['ns'] and
                        self.page['ack_ns']<=receipt['ready_ns']<=monotonic_ns(),'invalid archive receipt')

        def replay(self):
            if not self.wait_for(lambda:graph_ready(self),'complete frozen local graph'):
                return
            previous=node.bag.frames
            node.bag.frames=self.input_frames
            try:
                super().replay()
            finally:
                node.bag.frames=previous
            require(self.count==len(rows),'truncated replay')

    node.Perception=LoggedPerception
    try:
        node.main()
    finally:
        node.Perception=original


if __name__=='__main__':
    role=sys.argv.pop(1)
    output=Path(os.environ['SCOUT_OCTOBER_OUTPUT'])
    ctl.check_run(output)
    {'producer':producer,'planner':planner}[role](output,ctl.inputs())
