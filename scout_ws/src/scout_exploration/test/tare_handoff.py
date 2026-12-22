"""Opt-in dispatch experiment. No node, new target generator, or implicit default.

Stage this module and the frozen tunnel_wire/tunnel_observations readers beside
sim_bridge.py in a separate experiment. make_engine(bridge, mode) replaces only
TareEngine(bridge). The original native stream and live goal lease stay intact.
"""
from dataclasses import dataclass
from math import dist, remainder, tau
from tunnel_wire import first_motion

MODES = ("refresh", "same_lattice", "first_translation")
MAX_TICKS = 150  # existing experiment horizon. Never extend a long/stationary path.


def require(ok, why):
    if not ok:
        raise ValueError(why)


def leading_ticks(route):
    """Count controller intervals, including turn tails. None gives no commitment."""
    if len(route) < 2:
        return None
    pose, index = route[0][:3], 1
    for tick in range(1, MAX_TICKS+1):
        index, d, w = first_motion(pose, route, index)
        if d:
            return tick
        if not w:
            return None
        pose = (*pose[:2],remainder(pose[2]+w,tau))
    return None


@dataclass(frozen=True)
class Prefix:
    issued: int
    source: int
    through: int
    key: tuple
    exact_goal: tuple
    first_due: int | None
    translated: bool = False
    queued: int | None = None

    @classmethod
    def start(cls, version, p, key, route):
        n = leading_ticks(route)
        return cls(version, p["source_frame"], p["valid_through"], tuple(key), tuple(p["goal"]),
                   None if n is None else version+n-1)


def handoff(mode, current, p, key, *, tracking, old_blocked=False):
    """Return the transfer rule, not a permit. A live Engine must still revalidate."""
    require(mode in MODES, "choose one explicit dispatch mode")
    v, s = p["index"], p["source_frame"]
    if p["goal"] is None:
        require(s is None and p["valid_through"] is None and p["state"] not in ("new","held"),
                "unbound empty proposal")
        return "no_goal"
    require(type(v) is int and type(s) is int and s>=5 and s%5==0
            and s<=v<=p["valid_through"]==s+4 and p["state"]==("new" if v==s else "held"),
            "expired or mislabelled native group")
    if p["reset"] or not tracking:
        return "replace"
    if old_blocked:
        return "withdraw"
    if current is not None and current.queued is not None:
        require(mode=="first_translation", "queue in wrong experiment")
        if current.translated or current.first_due is None or v>current.first_due:
            return "apply_latest"
    elif p["state"]=="held":
        return "normal"
    if current is None or mode=="refresh":
        return "replace"
    if mode=="same_lattice" and current.first_due is not None and current.key==tuple(key):
        return "same_lattice"
    if (mode=="first_translation" and not current.translated and current.first_due is not None
            and current.issued<=v<=current.first_due):
        return "first_translation"
    return "replace"


def make_engine(bridge, mode):
    """Use existing TarePlanner's prepare/ingest/plan/feedback barriers unchanged."""
    from dataclasses import asdict, replace
    from sim_bridge import TareEngine
    from scout_navigation.engine import Engine, check_motion, quantize
    from types import SimpleNamespace
    from scout_navigation.motion import advance

    require(mode in MODES, "explicit dispatch mode required")

    class DispatchEngine(TareEngine):
        def __init__(self):
            super().__init__(bridge)
            self.prefix = self.binding = self.ack_pose = self.expected_pose = None
            self.expected_ds = 0.

        def _clear(self):
            self.path, self.hubs, self.word = [], [], ""
            self.target, self.target_locked = None, False
            self.intermediate = self.prefix_source = self.prefix = None

        def execution_feedback(self, event):
            if self.ack_pose is not None or not super().execution_feedback(event):
                return False
            pose = tuple(event["entity_xyyaw"])
            require(len(pose)==3, "missing real pose")
            if event["state"] in ("tracking","reached"):
                require(self.expected_pose is not None and dist(pose[:2],self.expected_pose[:2])<2.e-7
                        and abs(remainder(pose[2]-self.expected_pose[2],tau))<2.e-7,
                        "unexpected motion readback")
            if self.previous_feedback["failed"]:
                self.previous_feedback.update(
                    reset_routing_group=self.previous_feedback["source_frame"],
                    failed_motion_source=self.previous_feedback["motion_source"],
                    cancelled_pending=self.previous_feedback["pending_source"])
            if (self.prefix and event["state"]=="tracking" and self.expected_ds and
                    abs(dist(pose[:2],self.measured[:2])-abs(self.expected_ds))<2.e-7):
                self.prefix = replace(self.prefix,translated=True)
            self.ack_pose = pose
            return True

        def prepare(self, cloud, odom):
            try:
                require(self.proposal is None and (self.previous_feedback is None or self.ack_pose is not None),
                        "unconsumed proposal or missing real feedback")
                self.proposal = self.tare_bridge.submit(cloud,odom,self.previous_feedback)
            except BaseException:
                self._clear()
                self.goal, self.proposal = "", None
                raise

        def plan(self):
            p = self.proposal
            try:
                require(p and self.mission.version==p["index"] and self.mission.ns==p["stamp_ns"],
                        "wrong map version")
                if self.previous_feedback is not None:
                    require(self.ack_pose is not None and dist(self.ack_pose[:2],self.measured[:2])<2.e-7
                            and abs(remainder(self.ack_pose[2]-self.measured[2],tau))<2.e-7,
                            "feedback disagrees with current pose")
                self.ack_pose = None
                goal = p["goal"] or ""
                key = quantize(goal) if goal else None
                prev, v = self.prefix, p["index"]
                tracking = bool(self.previous_feedback and self.previous_feedback["ok"]
                                and self.last_exec=="tracking" and self.path)
                if p["state"]=="held":
                    require(self.binding==(p["source_frame"],goal,p["valid_through"]), "changed held target")
                old_hard = None
                if prev:
                    original = SimpleNamespace(goal=prev.exact_goal, mission=self.mission,
                                               mode=self.mode, sim_prior=self.sim_prior)
                    old_hard = Engine._goal_blocked(original)
                reason = handoff(mode,prev,p,key,tracking=tracking,old_blocked=old_hard is not None)
                transfer = reason in ("same_lattice","first_translation")
                if transfer:
                    # Only intermediate geometry may transfer. Never relabel an exact landing.
                    require(prev and self.intermediate is not None and self.target==self.goal
                            and self.prefix_source in ("measured_hub","prior_boundary"),
                            "cannot transfer a final goal")
                    self.target = goal
                elif reason!="normal":
                    self._clear()
                self.binding = (p["source_frame"],goal,p["valid_through"]) if goal else None
                self.goal = goal
                # Engine.plan checks the new hard stop box, the full retained suffix,
                # all gate centres, the true swept body and its terminal stop. On
                # rejection it may plan only toward this group's unexpired goal.
                row = super().plan()
                kept = bool(row["revalidated"] and transfer)
                if row["ok"]:
                    _,d,w = first_motion(self.measured,self.path,1)
                    require(check_motion(self.mission.layer,self.measured,(d,w))[0]=="ok",
                            "unsafe controller substep")
                    self.expected_pose = advance(self.measured,(d,w))[:3]
                    self.expected_ds = d
                else:
                    self.expected_pose = None
                    self.expected_ds = 0.
                if not row["ok"] or not row.get("intermediate"):
                    self.prefix = None
                elif not row["revalidated"]:
                    self.prefix = Prefix.start(v,p,key,self.path)
                elif kept and reason=="first_translation":
                    self.prefix = replace(prev,queued=p["source_frame"])
                if row["revalidated"] and self.prefix is not None:
                    require(prev is not None and self.prefix.issued==prev.issued,"changed dispatch origin")
                info = dict(mode=mode, rule=reason, transferred=kept, authorized=bool(row["ok"]),
                    original_goal_hard=old_hard,live_through=p["valid_through"],
                    pending_cancelled=prev.queued if prev and (p["reset"] or not row["ok"] or not tracking) else None,
                    original_dispatch=asdict(prev) if prev else None,
                    current_dispatch=asdict(self.prefix) if self.prefix else None,
                    permit_source=p["source_frame"] if row["ok"] else None,
                    motion_source=(self.prefix.source if self.prefix else p["source_frame"]) if row["ok"] else None,
                    pending_source=self.prefix.queued if self.prefix else None,
                    applied_source=(p["source_frame"] if row["ok"] and not (self.prefix and self.prefix.queued)
                                    else None),
                    replaced_pending=(prev.queued if prev and prev.queued and prev.queued!=p["source_frame"] else None))
                row["handoff"] = info
                # Existing reset routing is bound to the live group. Record the
                # original motion source separately, including on a failed step.
                self.previous_feedback.update(motion_source=info["motion_source"],
                    permit_source=info["permit_source"],pending_source=info["pending_source"])
                return row
            except BaseException:
                self._clear()
                self.goal, self.proposal, self.expected_pose = "", None, None
                raise

    return DispatchEngine()
