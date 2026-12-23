"""Optional AEDE exploration recovery. No launch, ROS, journal, map or controller."""
from math import ceil, dist
from scout_navigation.engine import Engine, check_motion
from scout_navigation.terrain import world
from scout_navigation.motion import angle, advance
from .gate_history import refresh, remember
from .relay import offer, issue, intent_loss
from .path_value import TICK

PROFILES = ("off", "rolling", "truncate", "arrival")
_TERMINAL = ("reached", "invalidated", "failed", "rejected", "stopped", "fault")


def make_engine(goal="", *, relay_profile="off", **engine_kwargs):
    """Use one Engine and its own Mission. The caller supplies the AEDE transport."""
    if relay_profile == "off":
        return Engine(goal, **engine_kwargs)
    return RelayEngine(goal, relay_profile=relay_profile, **engine_kwargs)


def control_count(points):
    return 1 + sum(max(0, ceil(max((dist(a[:2], b[:2])-1.e-5)/.06,
                                    (abs(angle(b[2]-a[2]))-1.e-6)/.12)))
                   for a, b in zip(points, points[1:]))


def predict(p, points, word):
    if not word:
        return (0., 0.)
    q = points[1]
    c = word[0]
    if c in "FR":
        return ((1 if c == "F" else -1)*min(.06, dist(p[:2], q[:2])), 0.)
    return (0., max(-.12, min(.12, angle(q[2]-p[2]))))


class RelayEngine(Engine):
    """Revalidate a single local issue at a time, using the ordinary planner first."""
    def __init__(self, goal="", *, relay_profile, **kwargs):
        if kwargs.get("incremental_low", False) is not False:
            raise ValueError("incremental_low is unavailable with relay_profile")
        super().__init__(goal, **kwargs)
        if (relay_profile not in PROFILES[1:] or goal != "" or self.sim_prior is not True
                or self.mode != "exploration" or self.policy != "rate_path_ticks"
                or self.search_profile != "baseline" or self.update_profile != "full"
                or self.prefix_profile != "progress" or self.recovery or self.terminal_profile != "none"
                or not hasattr(Engine,"interrupt_exploration")):
            raise ValueError("requires AEDE rate_path_ticks exploration with baseline/full and interrupt support")
        self.relay_mode = relay_profile
        self.progress, self.failed = {}, {}
        self.gate_events = []
        self._last_issued_version = self._last_issued_ns = -1
        self._planning = False
        self._clear_relay()

    def _clear_relay(self):
        self.pending = self.expected = self.terminal_gear = None
        self.relay_entrance = ()
        self._prepared = self._active = self._revoked = self._stop_notice = None
        self.gate_events.clear()

    def interrupt_exploration(self, reason):
        if reason not in ("manual_goal", "return_home", "input_rejected"):
            raise ValueError("unknown exploration interruption")
        self._clear_relay()
        # No terminal feedback, no cooldown or failure insertion on a takeover.
        return super().interrupt_exploration(reason)

    def _stamp(self):
        d = self.decision or {}
        return (self.mission.ns, self.mission.version, self.mode, d.get("session"),
                d.get("decision_id"), self.target, self.word, tuple(self.path))

    def bind_issue(self, stamp_ns, version):
        """Single-threaded publish hook. Invoke exactly once before sending a new plan.

        An ambiguous key invalidates both associations. A repeated clock/version must
        never turn a late callback into completion of a different path.
        """
        self._active = None
        ticket, self._prepared = self._prepared, None
        if (type(stamp_ns) is not int or type(version) is not int or not ticket
                or type(self.issued_ns) is not int or type(self.issued_version) is not int
                or ticket != self._stamp() or (stamp_ns,version) != ticket[:2]
                or (self.issued_ns,self.issued_version) != ticket[:2]
                or version <= self._last_issued_version or stamp_ns <= self._last_issued_ns):
            raise ValueError("unprepared, repeated or mismatched dispatch")
        self._last_issued_ns, self._last_issued_version = stamp_ns, version
        self._active = ticket

    def choose(self):
        primary = super().choose()
        cut, self.pending = self.pending, None
        if self.mode != "exploration" or primary["ok"] or not self.bridge:
            return primary
        book = None
        if cut and not all(tuple(q) in self.mission.measured_seen for q in cut["remote_predicted_cells"]):
            kept,_ = offer(self,cut)
            if kept and kept["picks"]["truncate"] is not None:
                book=kept
        if book is None:
            book,_ = offer(self,None)
        if not book:
            return primary
        selection = book["picks"][self.relay_mode]
        if selection is None:
            return primary
        plan = issue(self,book,selection)
        self.relay_entrance = tuple(zip(self.bridge["points"],self.bridge["actions"]))
        self.target = world(plan["end"])
        self.terminal_gear = None
        return plan

    def _remaining(self):
        trip = (self.decision or {}).get("relay")
        if not trip:
            return super()._remaining()
        m=self.mission
        def revoke(reason):
            self._revoked = self._revoked or reason
            return None
        if (not self.expected or self.expected[0] != m.version
                or self._last_issued_version != m.version-1
                or self._last_issued_ns+TICK != m.ns):
            return revoke("unbound_step")
        _, expected, moved = self.expected
        if (dist(expected[:2],self.measured[:2])>1.e-6
                or abs(angle(expected[2]-self.measured[2]))>1.e-6):
            return revoke("pose_mismatch")
        if moved:
            if self.gear_source == "unknown" or expected[3] != self.measured[3]:
                return revoke("arrival_gear_unconfirmed")
            self.terminal_gear = dict(gear=self.measured[3],source=self.gear_source,version=m.version)
        reason=intent_loss(self,trip)
        if reason:
            return revoke(reason)
        carry=super()._remaining()
        if not carry:
            return revoke("remaining_route_invalid")
        points,word,_=carry
        if control_count(points)+m.version-trip["start_version"] != trip["ticks"]:
            return revoke("control_schedule_mismatch")
        if not word and (self.terminal_gear or {}).get("gear") != trip["end"][3]:
            return revoke("arrival_gear_mismatch")
        if check_motion(m.layer,self.measured,predict(self.measured,points,word))[0]!="ok":
            return revoke("current_substep_denied")
        return carry

    def _at_cut(self,trip):
        m=self.mission
        gear=self.terminal_gear or {}
        return (self.mode=="exploration" and m.version+1-trip["start_version"]==trip["ticks"]
                and len(self.path)==1 and self.word=="" and self.target==world(trip["end"])
                and self.path[0]==self.measured[:3] and dist(self.measured[:2],self.target[:2])<=1.e-6
                and abs(angle(self.measured[2]-self.target[2]))<=1.e-6 and gear.get("gear")==trip["end"][3]
                and gear.get("source") in ("odometry_twist","measured_displacement")
                and trip["start_version"]<gear.get("version",-1)<=m.version
                and not intent_loss(self,trip)
                and check_motion(m.layer,self.measured,(0.,0.))[0]=="ok")

    def feedback(self, state, path_stamp_ns=None, version=None):
        # Only Engine._plan_once may internally invalidate an old path without
        # transport fields. Never infer source_version from an anonymous callback.
        local = self._planning and state=="invalidated" and path_stamp_ns is None and version is None
        trip=(self.decision or {}).get("relay")
        if not local:
            if (type(path_stamp_ns) is not int or type(version) is not int or not self._active
                    or self._active!=self._stamp() or (path_stamp_ns,version)!=self._active[:2]
                    or (path_stamp_ns,version)!=(self.issued_ns,self.issued_version)
                    or (trip and self.mode!="exploration")):
                return False
            if state=="reached" and trip:
                # AEDE emits reached both before and after the stationary tick.
                # No progress, queue or visit is recorded from either packet alone.
                if self._stop_notice or not self._at_cut(trip):
                    return False
                self._stop_notice=self._active
                return True
        start=self.decision["plan"]["start"] if trip else None
        accepted=super().feedback(state,path_stamp_ns,version)
        if not accepted or state not in _TERMINAL:
            return accepted
        self._active=self._stop_notice=None
        if trip and self.decision is None:
            self.pending=self.expected=None
            remember(self,trip,start)
        return True

    def _confirm_stop(self):
        ticket,self._stop_notice=self._stop_notice,None
        if not ticket:
            return
        m=self.mission
        trip=(self.decision or {}).get("relay")
        stamp,v=ticket[:2]
        # Resolve only on the next admitted map and only after goal arbitration.
        # This does not authorize the tail. choose() must recheck it on this map.
        if (not trip or self.mode!="exploration" or self._active!=ticket
                or ticket[2:]!=self._stamp()[2:] or (self.issued_ns,self.issued_version)!=(stamp,v)
                or self._last_issued_version!=v or self._last_issued_ns!=stamp
                or m.ns!=stamp+TICK or m.version!=v+1 or not self.expected
                or self.expected[0]!=m.version or self.expected[2] or self.word or len(self.path)!=1
                or self.target!=world(trip["end"]) or (self.terminal_gear or {}).get("gear")!=trip["end"][3]
                or self.measured[3]!=0 or dist(self.measured[:2],self.target[:2])>1.e-6
                or abs(angle(self.measured[2]-self.target[2]))>1.e-6
                or check_motion(m.layer,self.measured,(0.,0.))[0]!="ok"):
            self._revoked="unconfirmed_stop"
            return
        if not super().feedback("reached",stamp,v):
            self._revoked="withdrawn_issue"
            return
        self.expected=self.pending=None
        self.progress[trip["intent_key"]]=trip["left_ticks"]
        if trip["tail"] and self.relay_mode!="rolling":
            self.pending=dict(trip,reached_version=v,observed_gear=self.terminal_gear.copy())

    def plan(self):
        self._revoked=None
        self._confirm_stop()
        self._prepared=self._active=None
        if self.mode!="exploration":
            if self.decision or self.pending or self.expected:
                self.interrupt_exploration("manual_goal")
        else:
            refresh(self)
        self._planning=True
        try:
            status=super().plan()
        finally:
            self._planning=False
        trip=(self.decision or {}).get("relay")
        if trip:
            step=predict(self.measured,self.path,self.word)
            if (self.mode!="exploration" or not status["ok"]
                    or check_motion(self.mission.layer,self.measured,step)[0]!="ok"
                    or control_count(self.path)+self.mission.version-trip["start_version"]!=trip["ticks"]):
                raise ValueError("unbound relay control")
            self.expected=self.mission.version+1,advance(self.measured,step),bool(step[0])
            # Only the approved head enters word/path/global_path. Do not expose
            # the raw denied menu or the unissued word in public status either.
            status["exploration_choice"]={k:v for k,v in status["exploration_choice"].items() if k!="route_audit"}
            status.update(goal_type="relay", relay_profile=self.relay_mode,
                relay={k:trip[k] for k in ("end","ticks","left_ticks","local_gain","whole_gain",
                       "start_version","ledger_sha256","remote_predicted_count")},
                relay_measured_since_dispatch=len(self.mission.measured_seen)-trip["start_measured_cells"])
        if self._revoked:
            status["relay_revoked"]=self._revoked
        if self.gate_events:
            status["relay_gate_events"],self.gate_events=self.gate_events,[]
        self._prepared=self._stamp()
        return status
