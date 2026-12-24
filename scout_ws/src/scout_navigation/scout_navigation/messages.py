"""ROS 2 transport. All internal positions are ENU in the common map frame."""
from array import array
from math import atan2, cos, isfinite, sin, tau
import numpy as np

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from . import lattice as T
from .storage import SIZE


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def xytheta(pose):
    q, p = pose.orientation, pose.position
    if (not all(isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            or abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) > 1e-3):
        raise ValueError("invalid 3-D position or quaternion")
    return p.x, p.y, atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def decode_grid(msg):
    """grid_map uses Eigen column-major packing, outer column then inner row."""
    info, dims = msg.info, 241
    q = info.pose.orientation
    if (msg.outer_start_index or msg.inner_start_index or
            any(abs(v - dims*T.S) > 1e-5 for v in (info.length_x, info.length_y)) or
            abs(q.x) + abs(q.y) + abs(q.z) > 1e-6 or len(msg.layers) != len(msg.data)
            or len(set(msg.layers)) != len(msg.layers)):
        raise ValueError("expected a centered world-aligned 241x241 GridMap")
    x, y, _ = xytheta(info.pose)
    arrays = dict(zip(msg.layers, msg.data))

    def read(key):
        d = arrays[key]
        if (d.layout.data_offset or len(d.layout.dim) != 2
                or [v.label for v in d.layout.dim] != ["column_index", "row_index"]
                or [v.size for v in d.layout.dim] != [dims, dims]
                or [v.stride for v in d.layout.dim] != [dims*dims, dims]):
            raise ValueError("unexpected GridMap layout for " + key)
        return np.asarray(d.data, dtype=np.float32).reshape(dims, dims).T
    packet = {"ns": stamp_ns(msg.header), "xy": (x, y, info.resolution), "h": read("h")}
    for key in ("ph", "v", "me", "ob", "hard", "fresh", "expired"):
        if key in ("hard", "fresh", "expired") and key not in arrays:
            continue
        a = read(key)
        if not ((a == 0) | (a == 1)).all():
            raise ValueError("non-binary " + key)
        packet[key] = a.astype(bool)
    packet["s"] = np.stack([read(f"s{k}") for k in range(8)])
    return packet


def stamped(header, p, z):
    out = PoseStamped(header=header)
    out.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(z))
    out.pose.orientation.z, out.pose.orientation.w = sin(p[2]/2), cos(p[2]/2)
    return out


def path(header, points, z):
    return Path(header=header, poses=[stamped(header, p, z) for p in points])


class RouteBuffer:
    """Immediate CDR only. Retain poses of unmodified tuples in a carried route."""
    def __init__(self):
        self.header = Header()
        self.height = None
        self.previous = {}

    def update(self, header, points, z):
        self.header.stamp = header.stamp
        self.header.frame_id = header.frame_id
        height = float(z).hex()
        old = self.previous if height == self.height else {}
        current = {}
        message = Path(header=self.header)
        for p in points:
            saved = old.get(id(p))
            # A fresh measured start, even if very close, must be re-encoded.
            if saved is not None and saved[0] is p:
                pose = saved[1]
            else:
                pose = stamped(self.header, p, z)
            if type(p) is tuple:
                current[id(p)] = p, pose
            message.poses.append(pose)
        self.previous, self.height = current, height
        return message


class TrajectoryBuffer:
    """A private Path for immediate serialization on the single-threaded planner.

    The engine appends immutable measured XYZ-yaw tuples. Reuse only their
    projected geometry. All nested headers still carry the current map stamp.
    """
    def __init__(self):
        self.header = Header()
        self.message = Path(header=self.header)
        self.samples = []
        self.height = None

    def update(self, header, points, z):
        # Never edit a header owned by perception or another output topic.
        self.header.frame_id = header.frame_id
        self.header.stamp = header.stamp
        height = float(z).hex()
        n = len(self.samples)
        if (height != self.height or n > len(points) or
                any(a is not b for a, b in zip(self.samples, points))):
            self.samples.clear()
            self.message.poses.clear()
            self.height = height
            n = 0
        for p in points[n:]:
            self.message.poses.append(stamped(self.header, p, z))
            self.samples.append(p)
        return self.message


def observed(header, m, z, *, undriven=False):
    # Historical observation and hard veto are distinct from current HT confidence.
    out = OccupancyGrid(header=header)
    bounds = list(m.tiles)
    x, y = min(i for i,j in bounds)*SIZE, min(j for i,j in bounds)*SIZE
    w, h = (1+max(i for i,j in bounds))*SIZE-x, (1+max(j for i,j in bounds))*SIZE-y
    if w*h > 16_000_000:
        raise ValueError("observed grid bounding box too large; check map continuity")
    grid = np.full((h, w), -1, dtype=np.int8)
    for (i, j), tile in m.tiles.items():
        u, v = i*SIZE-x, j*SIZE-y
        block = grid[v:v+SIZE, u:u+SIZE]
        if undriven:
            block[tile["undriven"]] = 100
        else:
            block[tile["seen"]] = 0
            block[tile["veto"]] = 100
    known = grid >= 0
    xs = np.flatnonzero(known.any(axis=0))
    if len(xs):
        ys = np.flatnonzero(known.any(axis=1))
        x0, y0 = int(xs[0]), int(ys[0])
        grid = grid[y0:ys[-1]+1, x0:xs[-1]+1]
        x, y, (h, w) = x+x0, y+y0, grid.shape
    else:
        x, y = m.root[:2]
        w = h = 1
        grid = grid[:1, :1]
    out.info.width, out.info.height, out.info.resolution = int(w), int(h), T.S
    out.info.origin.position = Point(x=float(x-.5)*T.S, y=float(y-.5)*T.S, z=float(z))
    out.data = array('b', grid.tobytes())
    return out


def exploration_markers(header, decision, z):
    """Render proposals at decision time, never an extra path or driven segment."""
    out = MarkerArray()

    def group(name, width, rgb, kind=Marker.LINE_LIST):
        marker = Marker(header=header, ns=name, id=0, type=kind, action=Marker.DELETE)
        marker.pose.orientation.w = 1.
        marker.scale.x = marker.scale.y = marker.scale.z = width
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = *rgb, 1.
        out.markers.append(marker)
        return marker.points

    orange = (1., .53, .12)
    sites = group("exploration_candidates", .15, orange, Marker.SPHERE_LIST)
    headings = group("candidate_headings", .033, orange)
    choice = group("selected_first_goal", .051, (.33, 1., .65))
    limited = group("first_budget_limit", .036, (.56, .68, .84))
    unknown = group("first_unverified", .033, (.81, .83, .92))
    rejected = group("first_pose_rejected", .043, (.95, .55, .87))
    verified = group("verified_hypothesis_only", .046, (.56, .80, 1.))
    estimated = group("estimated_hypothesis_only", .04, (.87, .78, .99))

    def at(q, along, side=0., level=.57):
        angle = T.TH[q[2]]
        c, s = cos(angle), sin(angle)
        return Point(x=float(q[0]*T.S + along*c-side*s), y=float(q[1]*T.S + along*s+side*c),
                     z=float(z+level))

    def segment(layer, q, a, b, level=.57):
        layer.extend((at(q, *a, level=level), at(q, *b, level=level)))

    def arrow(layer, q, length):
        segment(layer, q, (.09,), (length,))
        for side in (-.08,.08):
            segment(layer, q, (length-.11, side), (length,))

    decision = decision or {}
    picked = decision.get("choice") or {}
    first = picked.get("goal")
    for item in decision.get("candidates", ()):
        q = item["goal"]
        sites.append(at(q, 0., level=.09))
        if not first or q[:3] != first[:3]:
            arrow(headings, q, .37)
    if first:
        arrow(choice, first, .50)
        # A square distinguishes the selected goal from a circular route waypoint.
        corners = [(.21,.21),(-.21,.21),(-.21,-.21),(.21,-.21),(.21,.21)]
        for a, b in zip(corners, corners[1:]):
            segment(choice, first, a, b, .61)

    root = decision.get("root")
    for failure in decision.get("failures", ()):
        if not root or failure.get("start") != root or not failure.get("goal"):
            continue  # A failed second leg says nothing about a first-leg goal.
        q, status = failure["goal"], failure["status"]
        if status in {"time_budget", "hybrid_budget", "astar_budget", "edge_budget"}:
            # Search/time cap: separated strokes, never a blocked map cell.
            for lo, hi in ((.09,.18),(.25,.34)):
                segment(limited, q, (lo,), (hi,))
            segment(limited, q, (.34,-.07), (.34,.07))
        elif status in {"unsupported_pose", "goal_hard_obstacle", "hard_obstacle"}:
            segment(rejected, q, (.09,), (.28,))
            for side in (-.074,.074):
                segment(rejected, q, (.28,side), (.42,-side))
        else:
            for side in (-.07,.07):
                segment(unknown, q, (.22,side), (.34,))
    follow = picked.get("next_goal")
    if first and follow:
        layer = verified if picked.get("continuation") == "verified" else estimated
        # Disconnected dashed halo. There is no command from first to follow.
        for j in range(12):
            a = tau*j/12
            b = a+.29
            segment(layer, follow, (.31*cos(a),.31*sin(a)), (.31*cos(b),.31*sin(b)), .65)
        for side in (-.09,.09):
            segment(layer, follow, (.36,side), (.48,), .65)
    for marker in out.markers:
        if marker.points:
            marker.action = Marker.ADD
    return out


def prior_marker(header, mission, z, body):
    """Only cells of this plan's body sweep supported solely by the fixed simulation prior."""
    mark = Marker(header=header, ns="prior_only_sweep", id=0, type=Marker.POINTS, action=Marker.DELETE)
    mark.pose.orientation.w = 1.
    mark.scale.x = mark.scale.y = T.S * .82
    mark.color.r, mark.color.g, mark.color.b, mark.color.a = .78, .56, 1., .77
    mark.points = [Point(x=float(i)*T.S, y=float(j)*T.S, z=float(z))
                   for i, j in sorted(q for q in body if q in mission.prior
                                      and q not in mission.direct and q not in mission.veto)]
    if mark.points:
        mark.action = Marker.ADD
    return mark


def _hub_points(xy, heads, z):
    a = Point(x=float(xy[0])*T.S, y=float(xy[1])*T.S, z=float(z+.01))
    fan = []
    for h in heads:
        fan.extend((a, Point(x=a.x+.21*cos(T.TH[h]), y=a.y+.21*sin(T.TH[h]), z=a.z)))
    return a, tuple(fan)


class RoadmapBuffer:
    """Private read-only point geometry for the immediate CDR writer only."""
    def __init__(self):
        self.height = None
        self.sites = {}

    def update(self, header, engine, z):
        height = float(z).hex()
        previous = self.sites if height == self.height else {}
        current = {}

        def hub(xy, heads, level):
            key = xy, tuple(heads)
            current[key] = previous.get(key) or _hub_points(xy, key[1], level)
            return current[key]

        result = markers(header, engine, z, _hub=hub)
        # Drop disappeared sites. Never retain a graph, edge, stamp or decision.
        self.sites, self.height = current, height
        return result


def markers(header, engine, z, *, _hub=_hub_points):
    g = engine.graph
    out = MarkerArray()

    def layer(label, kind, size, color, target=out):
        item = Marker(header=header, ns=label, id=0, type=kind, action=Marker.ADD)
        item.pose.orientation.w = 1.
        item.scale.x = item.scale.y = item.scale.z = float(size)
        item.color.r, item.color.g, item.color.b, item.color.a = color
        target.markers.append(item)
        return item.points

    def point(q, offset=0.):
        return Point(x=float(q[0])*T.S, y=float(q[1])*T.S, z=float(z+offset))

    def edge(items, p, q, offset):
        a, b = point(p, offset), point(q, offset)
        items.extend([a, b])
        bearing = atan2(b.y-a.y, b.x-a.x)
        for side in [-.42, .42]:
            items.extend([b, Point(x=b.x-.18*cos(bearing+side),
                                   y=b.y-.18*sin(bearing+side), z=b.z)])

    hubs = layer("visited_hubs", Marker.SPHERE_LIST, .18, (.13, .36, .98, 1.))
    unseen = layer("scanned_undriven", Marker.SPHERE_LIST, .19, (.06, .86, 1., 1.))
    directions = layer("heading_ports", Marker.LINE_LIST, .021, (.05, .25, .57, .94))
    proposed = layer("candidate_only", Marker.LINE_LIST, .025, (.37, .43, .56, .80))
    passed = layer("verified_arcs", Marker.LINE_LIST, .055, (.98, .72, .03, 1.))
    withdrawn = layer("withdrawn_arcs", Marker.LINE_LIST, .055, (.95, .09, .49, 1.))
    projected = {}

    def at_base(xy):
        if xy not in projected:
            projected[xy] = point(xy)
        return projected[xy]

    for xy, hs, _ in g.sites.values():
        centre, fan = _hub(xy, hs, z)
        (unseen if xy in g.unvisited else hubs).append(centre)
        directions.extend(fan)
        for other in sorted({v[:2] for v in g._nearby(xy)}):
            if other > xy:
                proposed.extend([at_base(xy), at_base(other)])
    for (u, v), item in g.edges.items():
        if item["ok"]:
            edge(passed, u, v, .05)
    for old in g.feedback:
        if old["status"] == "withdrawn":
            edge(withdrawn, old["start"], old["target"], .06)
    for item in out.markers:
        if not item.points:
            item.action = Marker.DELETE
    return out, exploration_markers(header, engine.decision, z)
