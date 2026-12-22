"""Causal TARE-to-Scout goal adapter for recorded prefixes, without ROS or actuation."""
from dataclasses import asdict, dataclass
from math import atan2, cos, dist, isfinite, sin
import numpy as np


GROUP_SIZE = 5
GROUP_TOPICS = frozenset(("way_point", "global_path", "local_path", "exploration_finish",
                          "runtime", "runtime_breakdown"))


def require(value, message):
    if not value:
        raise ValueError(message)


@dataclass(frozen=True)
class Hint:
    source_frame: int
    source_ns: int
    published_wall_ns: int
    received_s: float
    complete_s: float
    sensor_xyz: tuple
    source_pose: tuple
    source_sensor_xyz: tuple
    mount_xyz: tuple
    goal: tuple
    valid_from: int
    valid_through: int


class WaypointAdapter:
    """One fresh non-simulation Engine per recorded mission, one query per new HT.

    An ingress denial leaves the goal active but always discards the route.
    The next observation must pass fresh navigation checks. No pose is inferred
    from a chosen route, and nothing in this adapter sends motion or feedback.
    """

    def __init__(self, engine):
        require(engine.mode == "navigation" and not engine.sim_prior and engine.mission is None
                and engine.goal == "", "supply a fresh empty navigation Engine without simulation prior")
        self.engine = engine
        self.frame = self.ns = 0
        self.pending = {}
        self.hint = None
        self.startup = None
        self.latest_group = 0
        self.last_elapsed = -1.
        self.last_waypoint_wall_ns = -1
        self.base_pose = self.mount = self.sensor_xyz = None
        self.last_outcome = "waiting"
        self.fault = None

    def _clear(self):
        self.engine.path, self.engine.hubs, self.engine.word = [], [], ""
        self.engine.target, self.engine.goal = None, ""
        self.engine.target_locked = False
        self.engine.result = self.engine.intermediate = self.engine.prefix_source = None
        self.engine.terminal_word = ""

    def _abort(self, exc):
        self._clear()
        self.fault = str(exc)
        self.hint = None
        self.pending.clear()

    def receive(self, event):
        """Consume a single TARE output in receipt order, after its scan prefix.

        Only the last of six messages makes a group available. No re-planning
        occurs in this callback. An invalid stream terminates the offline audit.
        """
        try:
            return self._receive(event)
        except Exception as exc:
            self._abort(exc)
            raise

    def _receive(self, event):
        require(self.fault is None, "invalidated stream")
        topic, n = event["topic"], event["prefix_frames"]
        t = float(event["elapsed_s"])
        require(isfinite(t) and t >= 0 and t >= self.last_elapsed, "out-of-order receipt")
        require(topic in GROUP_TOPICS and type(n) is int and n == self.frame, "stale or future output")
        self.last_elapsed = t
        if topic == "way_point":
            xyz = tuple(map(float,event["xyz"]))
            require(len(xyz) == 3 and all(map(isfinite,xyz)) and event["frame"] == "map",
                    "nonfinite or non-map waypoint")
            wall = event["stamp_ns"]
            require(type(wall) is int and wall > self.last_waypoint_wall_ns, "duplicate or old waypoint")
            self.last_waypoint_wall_ns = wall
            if n == 0:
                require(self.startup is None, "duplicate initialization waypoint")
                self.startup = xyz
                return dict(event="excluded_initialization", sensor_xyz=xyz, prefix_frames=0)
        require(n > 0 and n % GROUP_SIZE == 0 and n > self.latest_group, "invalid or completed group")
        require(topic not in self.pending, "duplicate topic in group")
        if topic in ("global_path", "local_path"):
            require(event["frame"] == "map", "unexpected path frame")
        if topic == "exploration_finish":
            require(type(event["data"]) is bool, "invalid finish flag")
        # Keep metadata, never a path suitable for execution.
        self.pending[topic] = dict(xyz=xyz, stamp_ns=wall, elapsed_s=t) if topic == "way_point" else (
            event["data"] if topic == "exploration_finish" else True)
        if self.pending.keys() != GROUP_TOPICS:
            return None
        point = self.pending["way_point"]
        self.latest_group = n
        finish = self.pending["exploration_finish"]
        self.pending.clear()
        self._clear()
        if finish:
            self.hint = None
            return dict(event="finish_reported_no_return_policy", prefix_frames=n)
        x,y,_ = point["xyz"]
        a,b,_ = self.sensor_xyz
        require(dist((a,b),(x,y)) > 1.e-8, "no bearing for coincident sensor and waypoint")
        # PointStamped has no orientation. Freeze a planar bearing at receipt,
        # subtract the calibrated horizontal sensor offset at that bearing.
        yaw = atan2(y-b,x-a)
        dx,dy,_ = self.mount
        goal = (x - cos(yaw)*dx + sin(yaw)*dy, y - sin(yaw)*dx - cos(yaw)*dy, yaw)
        self.hint = Hint(n,self.ns,point["stamp_ns"],point["elapsed_s"],t,point["xyz"],
                         self.base_pose,self.sensor_xyz,self.mount,goal,n+1,n+GROUP_SIZE)
        return dict(event="latched", **asdict(self.hint))

    def ingest(self, packet, measured_xyyaw, base, lidar):
        """Ingest one real observation and return an auditable result. No command is issued."""
        try:
            return self._ingest(packet, measured_xyyaw, base, lidar)
        except Exception as exc:
            self._abort(exc)
            raise

    def _ingest(self, packet, measured_xyyaw, base, lidar):
        require(self.fault is None, "invalidated stream")
        self._clear()
        stamp = int(packet["ns"])
        require(stamp > self.ns, "stale or duplicate HT stamp")
        require("hard" in packet and "fresh" in packet, "registered HT with hard/fresh required")
        require(not self.pending, "new input before completion of recorded output group")
        pose = tuple(map(float,measured_xyyaw))
        for matrix in (base,lidar):
            require(matrix.shape == (4,4) and np.isfinite(matrix).all()
                    and np.allclose(matrix[3],(0,0,0,1),atol=1.e-9,rtol=0)
                    and np.allclose(matrix[:3,:3].T @ matrix[:3,:3],np.eye(3),atol=1.e-8,rtol=0)
                    and np.linalg.det(matrix[:3,:3]) > 0, "invalid transform")
        require(len(pose)==3 and dist(pose,(base[0,3],base[1,3],atan2(base[1,0],base[0,0]))) < 1.e-7,
                "HT pose and measured body differ")
        sensor = tuple(map(float,lidar[:3,3]))
        mount = tuple(map(float,base[:3,:3].T @ (lidar[:3,3]-base[:3,3])))
        require(self.mount is None or dist(self.mount,mount)<1.e-7, "sensor translation changed")
        if self.frame == 0 and self.startup is not None:
            unit = lidar[:2,0] / np.linalg.norm(lidar[:2,0])
            require(dist(self.startup[:2],lidar[:2,3]+12*unit) < 1.e-5
                    and abs(self.startup[2]-sensor[2]) < 1.e-5, "unexpected initialization waypoint")
        self.frame += 1
        self.ns = stamp
        self.base_pose, self.mount, self.sensor_xyz = pose,mount,sensor
        e = self.engine
        e.ingest(packet,pose)
        require(e.mission.ns == stamp and e.mission.version == self.frame and not e.mission.prior,
                "mission changed or prior present")
        old = self.last_outcome
        action = "wait_for_computed_hint"
        expired = None
        if self.hint and self.frame > self.hint.valid_through:
            expired = self.hint.source_frame
            self.hint = None
            action = "expired_wait"
        if self.hint:
            require(self.hint.valid_from <= self.frame <= self.hint.valid_through
                    and stamp > self.hint.source_ns, "hint outside validity window")
            e.goal = self.hint.goal
            action = "plan_new_hint" if self.frame == self.hint.valid_from else (
                "retry_after_rejection" if old == "rejected" else "replan_held_hint")
            result = e.plan()
            require(result["stamp_ns"] == stamp and result["version"] == self.frame
                    and result["requested_goal"] == self.hint.goal and not result["revalidated"],
                    "stale or mismatched plan")
            self.last_outcome = "verified" if result["ok"] else "rejected"
            if result["ok"]:
                require(bool(e.path) and result["swept_unsupported_cells"] == 0
                        and result["swept_hard_cells"] == 0 and result["prior_checks"] == 0,
                        "unverified route")
            else:
                require(not e.path and not e.word and result["path_poses"] == 0, "residual route")
        else:
            # Never route a startup, expired or absent hint, including a stale
            # Engine goal. Report access separately from target availability.
            self.last_outcome = "waiting"
            result = None
        return dict(frame=self.frame,stamp_ns=stamp,body_xyyaw=pose,lidar_xyz=sensor,
                    mount_xyz=mount,ingress=bool(e.bridge),ingress_why=e.why,
                    measured_cells=len(e.mission.measured_seen),prior_cells=len(e.mission.prior),
                    source_frame=self.hint.source_frame if self.hint else None,
                    expired_source=expired,goal=self.hint.goal if self.hint else None,
                    action=action,previous=old,outcome=self.last_outcome,
                    stop_required=self.last_outcome!="verified",navigation=result,
                    path=list(e.path),executed=False)
