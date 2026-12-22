"""One native proposal per complete five-scan group, one Scout planning pass per HT."""
from math import isfinite
from time import monotonic

from scout_navigation.engine import Engine
from scout_navigation.messages import stamp_ns, xytheta, decode_grid
from sim_stream import DT, SimStream, goal_for
from waypoint_adapter import GROUP_TOPICS, require


class SimBridge:
    def __init__(self, stream, native):
        self.stream,self.native = stream,native
        self.active = self.failed_group = self.finished = self.fault = None

    def submit(self, cloud, odom, previous_feedback=None):
        try:
            return self._submit(cloud,odom,previous_feedback)
        except BaseException as exc:
            self.active = None
            self.fault = str(exc)
            raise

    def request_reselection(self, feedback):
        require(self.active and feedback['source_frame']==self.active['source_frame']
                and self.failed_group!=self.active['source_frame'],'no current target to reset')
        self.native.reset(feedback)
        self.failed_group = self.active['source_frame']
        self.active = None

    def _submit(self, cloud, odom, previous):
        require(self.fault is None,'invalidated bridge')
        started = monotonic()
        sensor,registered,row = self.stream.convert(cloud,odom)
        n = row['index']
        reset = False
        if previous is not None:
            require(previous['version']==n-1 and previous['stamp_ns']==(n-1)*DT,'feedback for wrong frame')
            if self.active and previous['source_frame']==self.active['source_frame']:
                if previous['failed'] and self.failed_group!=self.active['source_frame']:
                    self.request_reselection(previous)
                    reset = True
                elif previous['at_final_goal']:
                    self.active = None
        group = self.native.scan(sensor,registered,row)
        require(set(group)==(GROUP_TOPICS if n%5==0 else set()),'incorrect output group')
        state = 'finished' if self.finished else ('await_first' if n<5 else 'wait_reselection')
        if group:
            self.active = None
            require(all(r['index']==n for r in group.values()),'late group')
            xyz = group['way_point']['xyz']
            goal = goal_for(xyz,row['axis_xyz'])
            if group['exploration_finish']['data'] or self.finished:
                self.finished = True
                state = 'finished'
            elif goal is None or not group['local_path']['xyz']:
                state = 'empty_or_degenerate'
            else:
                self.active = dict(source_frame=n,valid_through=n+4,goal=goal,sensor_xyz=xyz)
                state = 'new'
        elif self.active:
            require(n<=self.active['valid_through'],'expired native waypoint')
            state = 'held'
        data = self.active or dict(source_frame=None,valid_through=None,goal=None,sensor_xyz=None)
        return dict(**data,state=state,index=n,stamp_ns=row['stamp_ns'],cloud_sha256=row['cloud_sha256'],
                    previous_feedback=previous,reset=reset,waiting_ms=round(1000*(monotonic()-started),3))


class TareEngine(Engine):
    """The same navigation engine and fixed 3 m simulation prior as a designated goal."""
    def __init__(self, bridge):
        super().__init__(sim_prior=True,mode='navigation',prefix_profile='progress',
                         search_profile='baseline',update_profile='full')
        self.tare_bridge = bridge
        self.previous_feedback = self.proposal = self.last_row = None

    def execution_feedback(self, event):
        prev = self.previous_feedback
        if not (prev and event.get('path_stamp_ns')==prev['stamp_ns']
                and event.get('source_version')==prev['version']
                and event.get('stamp_ns')==prev['stamp_ns']+DT
                and event.get('nav_ack_ns')==prev['stamp_ns']
                and event.get('state') in ('tracking','reached','rejected','stopped','fault')):
            return False
        if not self.feedback(event['state'],prev['stamp_ns'],prev['version']):
            return False
        prev['execution'] = {k:event[k] for k in ('state','stamp_ns','path_stamp_ns','source_version')}
        if event['state'] in ('rejected','fault','stopped') and prev['ok']:
            prev['failed'] = True
        return True

    def prepare(self, cloud, odom):
        try:
            self.proposal = self.tare_bridge.submit(cloud,odom,self.previous_feedback)
            new_goal = self.proposal['goal'] or ''
            if self.proposal['state']!='held' or new_goal!=self.goal:
                self.path,self.hubs,self.word = [],[],''
                self.target,self.target_locked = None,False
            self.goal = new_goal
        except BaseException:
            self.goal,self.path,self.hubs,self.word = '',[],[],''
            self.target = self.proposal = None
            raise

    def plan(self):
        p = self.proposal
        require(p and self.mission.version==p['index'] and self.mission.ns==p['stamp_ns'],
                'proposal and live mission out of sync')
        row = super().plan()
        self.proposal = None
        if not p['goal']:
            require(not row['ok'] and not self.path,'motion without TARE goal')
        else:
            require(row['requested_goal']==p['goal'],'substituted target')
        if row['ok']:
            require(self.path and row['swept_unsupported_cells']==row['swept_hard_cells']==0,
                    'invalid body sweep')
        else:
            require(not self.path and not self.word,'residual path after rejection')
        self.previous_feedback = dict(version=row['version'],stamp_ns=row['stamp_ns'],source_frame=p['source_frame'],
                                      ok=row['ok'],status=row['status'],failed=bool(p['goal'] and not row['ok']),
                                      at_final_goal=row.get('at_final_goal',False),execution=None)
        row.update(tare=p,plan_ns=row['stamp_ns'],map_ns=row['stamp_ns'])
        self.last_row = row
        return row


def offline_step(engine, cloud, odom, grid):
    require(grid.header.frame_id=='map' and stamp_ns(grid.header)==stamp_ns(odom.header)==stamp_ns(cloud.header),
            'mismatched scan/odometry/HT')
    packet = decode_grid(grid)
    require('hard' in packet and 'fresh' in packet,'missing physical and direct observation channels')
    engine.prepare(cloud,odom)
    v = odom.twist.twist.linear.x
    gear = (1 if v>0 else -1) if isfinite(v) and abs(v)>.025 else None
    engine.ingest(packet,xytheta(odom.pose.pose),gear=gear)
    return engine.plan()
