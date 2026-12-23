"""Exercise actual ROS callbacks without DDS, simulator or a vehicle command."""
from collections import OrderedDict
from hashlib import sha256
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.serialization import deserialize_message
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from scout_navigation.engine import Engine
from scout_navigation.handoff import Handoff, deadline_ns
from scout_navigation.messages import stamp_ns, stamped, xytheta
from scout_navigation.node import Planner


class Sink:
    def __init__(self, key, records):
        self.key, self.records = key, records
        self.sent = []

    def publish(self, msg):
        self.records.append(self.key)
        self.sent.append(msg)


class Harness:
    join, grid, odom = Planner.join, Planner.grid, Planner.odom
    goal, publish, reject, execution = Planner.goal, Planner.publish, Planner.reject, Planner.execution

    def __init__(self, delay="0", engine=None):
        assert not rclpy.ok()
        self.sim, self.last, self.header, self.frame, self.z = True, -1, None, "map", 0.
        self.maps, self.odoms = OrderedDict(), OrderedDict()
        self.e = engine or Engine(mode="exploration", sim_prior=True, policy="rate_path_ticks")
        self.handoff, self.relay_profile = Handoff(deadline_ns(delay)), "off"
        self.records, self.errors = [], []
        self.out = {k: Sink(k, self.records) for k in ("path", "global_path", "trajectory", "observed",
                    "untraversed", "roadmap", "goal", "exploration_targets", "actions", "navigation_status")}

    def issue_header(self):
        return self.header

    def get_logger(self):
        return SimpleNamespace(info=lambda _: None, error=self.errors.append)

    def feed(self, page):
        ht, odom = page
        count = len(self.out["navigation_status"].sent)
        pair = [(self.grid, ht), (self.odom, odom)]
        for fn, msg in pair[::1 if count % 2 else -1]:
            fn(msg)
        self.grid(ht)
        self.odom(odom)
        row = json.loads(self.out["navigation_status"].sent[-1].data)
        for key in ("navigation_status", "actions", "path", "global_path"):
            assert len(self.out[key].sent) == count + 1
        assert row["stamp_ns"] == row["plan_ns"] == stamp_ns(ht.header)
        assert len(self.out["path"].sent[-1].poses) == row["path_poses"]
        assert row["ok"] == bool(self.e.path)
        return row


@pytest.fixture
def page():
    root = Path("/mnt/data/scout_research_20261219/tunnel_main_01")
    if not root.is_dir():
        pytest.skip("Requires the archived Tunnel observations")
    log = root / "arrival.jsonl"
    assert sha256(log.read_bytes()).hexdigest() == "a5cca5aaf606e7073892122bc607a1697e889c18852c3fca3a31e2a5cc31273a"
    index = {r["file"]: r["sha256"] for r in map(json.loads, log.read_bytes().splitlines())}
    def read(n):
        def get(k, cls):
            path = root / "wire" / f"{n:04}_{k}.cdr"
            raw = path.read_bytes()
            assert sha256(raw).hexdigest() == index[path.name]
            return deserialize_message(raw, cls)
        return get("ht", GridMap), get("odom", Odometry)
    return read


@pytest.mark.parametrize("value", ["-1", "nan", "inf", "bad", "1e100", "True"])
def test_duration_guards(value):
    with pytest.raises(ValueError, match="return_after_s"):
        deadline_ns(value)


def test_initial_measured_pose_and_clock_not_prior_origin():
    # Deliberately use an off-grid pose and a nonzero initial stamp.
    pose = (-.1698, 1.2201, -.232)
    calls = []
    m = SimpleNamespace(ns=5_100_000_000, version=1)
    e = SimpleNamespace(measured=(*pose, -1), mission=m, interrupt_exploration=calls.append,
                        manual_goal=calls.append)
    h = Handoff(deadline_ns("0.1000000001"))
    h.on_map(e)
    m.ns += 100_000_000
    m.version += 1
    e.measured = (0., 0., 0., 0)
    h.on_map(e)
    assert calls == []
    m.ns += 200_000_000
    m.version += 1
    h.on_map(e)
    h.on_map(e)
    assert calls == ["return_home", pose]
    assert (h.trigger, h.switch_version) == (5_400_000_000, 3)


def test_real_first_motion_handoff_once_and_new_map_manual(page):
    h = Harness("0.2")
    first = h.feed(page(1))
    m, g, trail = h.e.mission, h.e.graph, h.e.trajectory
    assert first["handoff"]["phase"] == "exploration" and first["ok"]
    previous = h.feed(page(2))
    assert previous["handoff"]["phase"] == "exploration" and h.e.decision
    history = m._scout_exploration
    old = (history.serial, history.reported, dict(history.cooldown))
    row = h.feed(page(3))
    d = row["handoff"]
    assert (d["phase"], d["start_ns"], d["return_trigger_ns"], d["switch_version"]) == (
        "return_home", 100_000_000, 300_000_000, 3)
    assert row["requested_goal"] == d["home"] == first["measured_pose"][:3]
    assert h.e.decision is None and "goal_type" not in row and not row["revalidated"]
    assert row["ok"] and not row["at_final_goal"] and not row["intermediate"]
    assert math.dist(h.e.path[0], h.e.measured[:3]) < 1.e-9 and math.dist(h.e.path[-1], h.e.goal) < 1.e-9
    assert all(mark.action == mark.DELETE for mark in h.out["exploration_targets"].sent[-1].markers)
    assert m is h.e.mission and trail is h.e.trajectory and g is h.e.graph and len(trail) == 3
    assert old == (history.serial, history.reported, history.cooldown)
    h.goal(stamped(h.header, (-.4, .08, 0.), 0.))
    h.goal(stamped(h.header, (-.3, .02, .03), 0.))
    assert not h.e.path and h.e.issued_ns is None and len(h.out["path"].sent) == 3
    manual = h.feed(page(4))
    assert manual["handoff"]["phase"] == "manual" and manual["handoff"]["switch_version"] == 4
    assert manual["requested_goal"] == pytest.approx([-.3, .02, .03])
    assert h.feed(page(5))["handoff"]["phase"] == "manual"
    assert not h.errors and not rclpy.ok()


def test_invalid_goal_cancels_timer_and_never_reissues_same_map(page):
    h = Harness(".1")
    h.feed(page(1))
    msg = stamped(h.header, (-.03, .2, 0.), 0.)
    h.goal(msg)
    msg.header.frame_id = "wrong"
    h.goal(msg)
    assert len(h.out["path"].sent) == 1 and not h.e.path and h.e.goal == ""
    row = h.feed(page(2))
    assert not row["ok"] and row["status"] == "input_rejected" and row["handoff"]["phase"] == "cancelled"
    row = h.feed(page(3))
    assert not row["ok"] and row["status"] == "waiting_goal" and row["handoff"]["return_trigger_ns"] is None


def test_bad_map_never_contributes_a_dispatch_or_changes_timer(page):
    h = Harness(".1")
    h.feed(page(1))
    bad = page(2)
    bad[1].child_frame_id = "wrong"
    rejected = h.feed(bad)
    assert rejected["status"] == "input_rejected" and not h.e.path and h.e.decision is None
    assert h.e.issued_ns is None and not h.out["global_path"].sent[-1].poses
    now = h.feed(page(3))
    assert now["handoff"]["return_trigger_ns"] == 300_000_000 and now["version"] == 2
    assert len(h.e.trajectory) == 2 and not h.e.mission._scout_exploration.cooldown


def test_hook_precedes_publication_and_unbound_feedback_is_ignored(page):
    h = Harness()
    h.relay_profile = "rolling"
    observed = []
    def bind(ns, v):
        assert (ns, v) == (h.e.issued_ns, h.e.issued_version)
        assert not h.records
        observed.append(("bound", ns, v))
    h.e.bind_issue = bind
    row = h.feed(page(1))
    assert "handoff" not in row
    assert observed == [("bound", 100_000_000, 1)]
    h.e.feedback = lambda *args: observed.append(args)
    event = dict(state="reached", path_stamp_ns=100_000_000, source_version=1)
    for invalid in (dict(version=1), dict(source_version=True), dict(source_version=1.0),
                    dict(source_version=None), dict(path_stamp_ns=1.e8), dict(path_stamp_ns=True)):
        request = dict(event, **invalid)
        if "version" in invalid:
            del request["source_version"]
        h.execution(String(data=json.dumps(request)))
    assert len(observed) == 1
    h.execution(String(data=json.dumps(event)))
    assert observed[-1] == ("reached", 100_000_000, 1)


@pytest.mark.parametrize("profile", ["rolling", "truncate", "arrival"])
def test_real_relay_engine_standard_first_issue_return_and_cancellation(page, profile):
    import sys
    from scout_exploration.runtime import make_engine
    e = make_engine(mode="exploration", sim_prior=True, policy="rate_path_ticks", relay_profile=profile)
    h = Harness(".1", e)
    h.relay_profile = profile
    first = h.feed(page(1))
    assert e._active is not None and first["ok"] and first["goal_type"] != "relay"
    assert e.decision and "relay" not in e.decision
    prior = e.issued_ns, e.issued_version
    now = h.feed(page(2))
    assert now["handoff"]["phase"] == "return_home" and now["ok"] and e._active is not None
    assert e.issued_version == 2 and e.decision is e.pending is e.expected is None
    assert e.mode == "navigation" and e.path and not e.feedback("reached", *prior)
    bad = stamped(h.header, (-.1, .2, 0.), 0.)
    bad.header.frame_id = "odom"
    h.goal(bad)
    assert e.pending is e.expected is e._active is e._prepared is None
    reject = h.feed(page(3))
    assert reject["status"] == "input_rejected" and not e.path and e.issued_ns is None
    empty = h.feed(page(4))
    assert empty["status"] == "waiting_goal" and not e.path and e._active is not None
    assert not e.feedback("reached", *prior)
    assert not any(name.split(".")[-1] in ("study_record", "trial_order", "cut_audit", "relay_trace_tools")
                   for name in sys.modules)


def test_failed_binding_rejects_before_any_route(page):
    from scout_exploration.runtime import make_engine
    e = make_engine(mode="exploration", sim_prior=True, policy="rate_path_ticks", relay_profile="rolling")
    h = Harness(".1", e)
    h.relay_profile = "rolling"
    original = e.bind_issue
    e.bind_issue = lambda ns, version: original(ns, version + 1)
    row = h.feed(page(1))
    assert row["status"] == "input_rejected" and "mismatched dispatch" in row["why"]
    assert h.records == ["path", "global_path", "actions", "navigation_status"]
    assert not h.out["path"].sent[-1].poses and not h.out["global_path"].sent[-1].poses
    assert e.pending is e.expected is e._active is e._prepared is e.issued_ns is None
    assert not e.decision and not e.mission._scout_exploration.cooldown
    e.bind_issue = original
    assert h.feed(page(2))["handoff"]["phase"] == "return_home"


def test_serialization_rejected_before_binding_or_any_motion(page, monkeypatch):
    import scout_navigation.node as transport
    h = Harness()
    real = transport.serialize_message
    seen = []
    def fail_approved_status(message):
        if isinstance(message, String):
            row = json.loads(message.data)
            if row.get("ok") and "sites" in row:
                raise TypeError("status serialization failure")
        return real(message)
    monkeypatch.setattr(transport, "serialize_message", fail_approved_status)
    h.e.bind_issue = lambda *key: seen.append(key)
    row = h.feed(page(1))
    assert row["status"] == "input_rejected" and row["why"] == "status serialization failure"
    assert seen == [] and h.records == ["path", "global_path", "actions", "navigation_status"]
    assert h.e.issued_version is h.e.issued_ns is h.e.decision is None
    assert not h.out["path"].sent[0].poses and not h.out["global_path"].sent[0].poses


def test_fault_after_path_does_not_publish_a_second_empty_command(page):
    from scout_navigation.node import DispatchError
    h = Harness()
    def broken(_):
        raise RuntimeError("writer unavailable")
    h.out["navigation_status"].publish = broken
    with pytest.raises(DispatchError, match="navigation_status"):
        h.feed(page(1))
    assert h.records[-1] == "path" and h.records.count("path") == 1
    assert h.out["path"].sent[0].poses and h.errors and not h.out["navigation_status"].sent
    with pytest.raises(DispatchError, match="cannot retract"):
        h.reject(RuntimeError("outer handler"))
    assert h.records.count("path") == 1 and len(h.out["actions"].sent) == 1


def test_legacy_planner_without_handoff_fields_can_publish_and_reject(page):
    h = Harness()
    del h.handoff, h.relay_profile
    assert h.feed(page(1))["ok"]
    bad = page(2)
    bad[1].child_frame_id = "wrong"
    assert h.feed(bad)["status"] == "input_rejected"


@pytest.mark.parametrize("profile", ["off", "rolling", "truncate", "arrival"])
def test_real_constructor_routes_only_opted_in_profile(monkeypatch, profile):
    from rclpy.node import Node
    from scout_exploration.runtime import RelayEngine
    settings = dict(mode="exploration", sim_prior=True, return_after_s="1.05",
                    relay_profile=profile, policy="rate_path_ticks", use_sim_time=True)

    class Stub(Planner):
        @property
        def context(self):
            return SimpleNamespace(get_domain_id=lambda: 77)

        def declare_parameter(self, name, default):
            return SimpleNamespace(value=settings.get(name, default))

        def get_parameter(self, name):
            return SimpleNamespace(value=settings[name])

        def create_publisher(self, typ, name, opts):
            return Sink(name, [])

        def create_subscription(self, *args, **kwargs):
            return None

        def get_logger(self):
            return SimpleNamespace(info=lambda _: None)
    monkeypatch.setattr(Node, "__init__", lambda *args, **kwargs: None)
    planner = Stub()
    assert not rclpy.ok() and planner.handoff.delay == 1_050_000_000
    assert type(planner.e) is (Engine if profile == "off" else RelayEngine)
    if profile != "off":
        assert planner.e.relay_mode == profile
    settings["use_sim_time"] = False
    with pytest.raises(ValueError, match="simulated time"):
        Stub()


def test_real_measurement_gain_does_not_credit_prior(page):
    h = Harness("0.1")
    first = h.feed(page(1))
    row = h.feed(page(2))
    info = row["handoff"]
    m = h.e.mission
    assert info["initial_measured_cells"] == first["measured_cells"]
    assert info["gained_measured_m2"] == pytest.approx((len(m.measured_seen)-first["measured_cells"])*.04**2)
    assert info["active_prior_only_cells"] == sum(xy not in m.direct and xy not in m.veto for xy in m.prior)
    assert info["home_z"] == page(1)[1].pose.pose.position.z


@pytest.mark.parametrize("manual", ["same_home", "invalid"])
@pytest.mark.parametrize("before", [True, False])
def test_return_detour_only_owns_active_return(page, before, manual):
    from scout_navigation.detour import Detours
    h = Harness()
    h.handoff = Handoff(deadline_ns(".1"), return_profile="detour")
    first = h.feed(page(1))
    assert first["handoff"]["phase"] == "exploration" and h.e.prefix_profile == "progress"
    assert "prefix_profile" not in first and h.e.detours is None
    home = h.handoff.home
    m, g = h.e.mission, h.e.graph
    if not before:
        previous = h.e.issued_ns, h.e.issued_version
        returned = h.feed(page(2))
        assert returned["handoff"]["phase"] == "return_home" and returned["prefix_profile"] == "detour"
        assert returned["requested_goal"] == list(home)
        assert not h.e.feedback("invalidated", *previous)
        assert h.e.path and h.e.issued_version == 2
        # Exercise old-goal state even when the short real route needs no observation leg.
        h.e.detours = Detours(home)
        h.e.detours.dead_ends.add(m.root[:2])
        h.e.detours.proof = {"version": m.version}
    version = m.version
    previous = h.e.issued_ns, h.e.issued_version
    msg = stamped(h.header, home, 0.)
    if manual == "invalid":
        msg.header.frame_id = "odom"
    h.goal(msg)
    assert h.e.goal == "" and h.e.target is h.e.detours is h.e.issued_ns is h.e.issued_version is None
    assert h.e.prefix_profile == "progress" and not h.e.path and len(h.out["path"].sent) == version
    assert not h.e.feedback("reached", *previous)
    now = h.feed(page(version + 1))
    if manual == "invalid":
        assert now["handoff"]["phase"] == "cancelled" and now["status"] == "input_rejected"
    else:
        assert now["handoff"]["phase"] == "manual" and now["requested_goal"] == pytest.approx(home)
        assert now["prefix_profile"] == "progress" and now["detour_proof"] is None
        assert now["ok"] and h.e.path and not h.e.feedback("reached", *previous)
    last = h.feed(page(version + 2))
    assert last["handoff"]["phase"] == now["handoff"]["phase"]
    assert (last["handoff"]["return_trigger_ns"] is None) == before
    assert h.e.detours is None and h.e.prefix_profile == "progress"
    assert m is h.e.mission and g is h.e.graph
    assert not rclpy.ok()


@pytest.mark.parametrize("delay, profile", [(0, "detour"), (1, "probe"), (1, "sensor"), (1, "")])
def test_no_unbound_return_profile(delay, profile):
    with pytest.raises(ValueError, match="return_profile"):
        Handoff(delay, return_profile=profile)


@pytest.mark.parametrize("scene", ["indoor", "tunnel"])
def test_node_detour_must_be_timed_local_simulated_exploration(monkeypatch, scene):
    from rclpy.node import Node
    settings = dict(mode="exploration", sim_prior=True, return_after_s="30", return_scene=scene,
                    return_profile="detour", use_sim_time=True, domain=77)

    class Stub(Planner):
        @property
        def context(self):
            return SimpleNamespace(get_domain_id=lambda: settings["domain"])

        def declare_parameter(self, name, default):
            return SimpleNamespace(value=settings.get(name, default))

        def get_parameter(self, name):
            return SimpleNamespace(value=settings[name])

        def create_publisher(self, typ, name, opts):
            return Sink(name, [])

        def create_subscription(self, *args, **kwargs):
            return None

        def get_logger(self):
            return SimpleNamespace(info=lambda _: None)
    monkeypatch.setattr(Node, "__init__", lambda *args, **kwargs: None)
    p = Stub()
    assert p.e.prefix_profile == "progress" and p.handoff.return_profile == "detour"
    assert p.handoff.delay == 30_000_000_000 and not rclpy.ok()
    valid = settings.copy()
    for key, val in (("mode", "navigation"), ("sim_prior", False), ("return_after_s", "0"),
                     ("return_scene", "garage"), ("return_scene", ""), ("domain", 79),
                     ("use_sim_time", False), ("default_goal", "0,0,0"), ("prefix_profile", "probe")):
        settings = dict(valid, **{key: val})
        with pytest.raises(ValueError):
            Stub()
