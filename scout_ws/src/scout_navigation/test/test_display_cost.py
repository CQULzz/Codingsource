"""The displayed trace and roadmap must keep the same geometry and stamps."""
from math import atan2, hypot, pi, remainder
from random import Random

from rclpy.serialization import serialize_message
from std_msgs.msg import Header

from scout_navigation import lattice as T
from scout_navigation.messages import TrajectoryBuffer, path
from scout_navigation.roadmap import _arrival_heads, _unvisited


def test_private_path_matches_fresh_serialization():
    history = TrajectoryBuffer()
    trace = []
    old = None
    for i in range(32):
        h = Header(frame_id="map" if i < 27 else "world")
        h.stamp.sec, h.stamp.nanosec = i, 993414985
        z = (.06 if i < 21 else (-0. if i < 25 else 0.))
        if i == 18:
            trace[0] = (-0., 3., pi)
        if i == 21:
            trace = trace[:6]
        if i == 28:
            trace.clear()
        if i % 3:
            trace.append((i*.13, -i*.02, i*.17))
        current = history.update(h, trace, z)
        assert current.header is not h
        assert serialize_message(current) == serialize_message(path(h, trace, z))
        if old is not None:
            assert old.stamp.sec == i-1
        old = h


def test_history_appends_only_new_samples_and_keeps_current_headers():
    history = TrajectoryBuffer()
    pts = [(i*.01, 1., 0.) for i in range(744)]
    h = Header(frame_id='map')
    h.stamp.sec = 9
    initial = history.update(h, pts, .06)
    before = serialize_message(initial)
    first = initial.poses[0]
    pts.append((0., 1., .7))
    h2 = Header(frame_id="map")
    h2.stamp.sec = 10
    after = history.update(h2, pts, .06)
    assert after.poses[0] is first
    assert all(p.header.stamp.sec == 10 for p in after.poses)
    assert before == serialize_message(path(h, pts[:-1], .06))
    assert serialize_message(after) == serialize_message(path(h2, pts, .06))


def test_distance_filter_only_discards_distant_visits():
    rng = Random(60)
    radius = hypot(T.A, T.B)+T.S/2**.5+.100001
    def coords(n):
        return {(rng.randint(-260, 300), rng.randint(-280, 300)) for _ in range(n)}
    sites = coords(600) | {(x, 0) for x in range(-40, 41)}
    for visits in (set(), {(0, 0)}, {(-39, 0), (19, -19)}, coords(748)):
        assert _unvisited(sites, visits) == {
            p for p in sites if all(hypot(p[0]-x, p[1]-y)*T.S > radius for x, y in visits)}


def test_heading_choice_is_keyed_by_all_current_headings():
    for heads in (tuple(range(16)), (3, 1), (8, 0), (4,), (0, 1, 2, 4, 7, 10)):
        for dx in range(-40, 41, 2):
            for dy in range(-40, 41, 3):
                yaw = atan2(dy, dx)
                answer = tuple(min(heads, key=lambda h: (abs(remainder(T.TH[h]-a, 2*pi)), h))
                               for a in (yaw, yaw+pi))
                assert _arrival_heads(dx, dy, heads) == answer
