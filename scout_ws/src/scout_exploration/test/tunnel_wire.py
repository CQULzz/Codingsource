"""Independent read-only Path, verdict and feedback audit. Does not import ROS.

The caller supplies controller statuses in version order, including its separately
authenticated terminal receipt. This module never authorizes or issues motion.
"""
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
from struct import unpack_from
from zipfile import ZipFile

if __package__:
    from .tunnel_observations import TICK, CDR, digest, payload, require, same_pose, unique
else:
    from tunnel_observations import TICK, CDR, digest, payload, require, same_pose, unique

NAV, PATH, ACTIONS, EXEC = TOPICS = tuple("/scout/"+s for s in
        ("navigation_status", "path", "actions", "execution_status"))
ACTION_KEYS = ("stamp_ns", "plan_ns", "version", "ok", "word")


def same_record(a, b):
    return json.dumps(a, sort_keys=True, allow_nan=False) == json.dumps(b, sort_keys=True, allow_nan=False)


def text_message(raw):
    require(len(raw) >= 9 and raw[:4] == b"\0\1\0\0", "bad string CDR")
    end = 8+unpack_from("<I", raw, 4)[0]
    require(9 <= end <= len(raw) <= ((end+3) & -4) and raw[end-1] == 0, "bad string extent")
    body = raw[8:end-1]
    obj = json.loads(body, object_pairs_hook=unique)
    require(isinstance(obj, dict) and type(obj["stamp_ns"]) is int, "expected stamped JSON object")
    return obj, body


def read_path(raw, ns):
    c = CDR(raw, ns)
    size = c.number("I")
    poses = []
    for _ in range(size):
        sec, nano = c.number("i"), c.number("I")
        require(nano < 10**9 and sec*10**9+nano == ns and c.string() == "map", "Path pose header")
        x, y, z, qx, qy, qz, qw = (c.number("d") for _ in range(7))
        require(all(map(math.isfinite, (x,y,z,qx,qy,qz,qw))) and abs(qx)+abs(qy) < 1.e-6 and
                abs(qz*qz+qw*qw-1.) < 1.e-6, "bad Path pose")
        poses.append((x, y, math.remainder(2*math.atan2(qz, qw), math.tau)))
    require(c.at == len(c.data), "bad Path trailer")
    return poses


def first_motion(pose, route, index):
    """Reproduce execute_path.next_motion at 0.6 m/s, 1.2 rad/s and 100 ms."""
    x, y, yaw = pose[:3]
    while index < len(route):
        tx, ty, target = route[index]
        dx, dy = tx-x, ty-y
        distance = math.hypot(dx, dy)
        if distance > 1.e-5:
            bearing = math.atan2(dy, dx)
            reverse = math.cos(target-bearing) < 0
            error = math.remainder(bearing-yaw+(math.pi if reverse else 0.), math.tau)
            if abs(error) < 1.e-6:
                return index, (-1 if reverse else 1)*min(.06, distance), 0.
        else:
            error = math.remainder(target-yaw, math.tau)
            if abs(error) < 1.e-6:
                index += 1
                continue
        return index, 0., math.copysign(min(.12, abs(error)), error)
    return index, 0., 0.


def controls(trajectory, statuses, routes, *, embedded=True):
    """Retain the previous index only for an identical active path, as on_path does."""
    active, index = [], 0
    counts = Counter()
    reached = []
    for v, nav in enumerate(statuses, 1):
        t, q, route = v*TICK, trajectory[v-1], routes[v]
        pose = q["odom_xyyaw"]
        require(nav["stamp_ns"] == nav["plan_ns"] == nav["map_ns"] == q["stamp_ns"] == t and
                type(nav["version"]) is int and nav["version"] == v and type(nav["ok"]) is bool and
                nav["status"] != "input_rejected" and same_pose(pose, nav["measured_pose"]),
                f"invalid NAV time, version or pose v{v}")
        require(nav["path_poses"] == len(route) and nav["ok"] == bool(route) and
                (not route or same_pose(route[0], pose)), f"Path count, permission or origin v{v}")
        if not route:
            require(not nav["word"], f"residual actions after refusal v{v}")
        if v == len(trajectory):
            continue  # terminal Path is inspected but never followed
        after = trajectory[v]
        require(after["source_version"] == v and after["nav_ack_ns"] == t and
                after["stamp_ns"] == t+TICK and (not nav["ok"] or after["source_plan_ns"] == t) and
                (not embedded or same_record(after["source_status"], nav)), f"controller NAV mismatch v{v}")
        if route:
            if route != active or q["state"] != "tracking":
                index = 1 if len(route)>1 else 0
            index, d, w = first_motion(pose, route, index)
            active = route
            done = index == len(route)
            if done:
                active = []
                reached.append(v+1)
            require(after["state"] == ("reached" if done else "tracking"), f"execution state v{v}")
            tag = "forward" if d>0 else "reverse" if d<0 else "pivot" if w else "arrival"
        else:
            active, d, w, tag = [], 0., 0., "refusal"
            require(after["state"] == "stopped", f"non-stopped refusal v{v}")
        require((d == 0.) == (after["signed_m"] == 0.) and (w == 0.) == (after["turn_rad"] == 0.)
                and math.dist((d,w), (after["signed_m"],after["turn_rad"])) < 1.e-12,
                f"first motion differs from Path v{v}")
        x, y, a = pose
        require(same_pose((x+d*math.cos(a),y+d*math.sin(a),a+w), after["odom_xyyaw"]),
                f"first motion not realized v{v}")
        counts[tag] += 1
    return dict(checked_steps=sum(counts.values()), first_motion_counts=dict(counts), arrivals=reached)


def feedback(events, trajectory, *, strict):
    """Keep every callback, including multiple messages at a single stamp."""
    last = 0
    per_stamp, states = Counter(), Counter()
    scenes = set()
    for event in events:
        t, source, ack = (event[k] for k in ("stamp_ns", "path_stamp_ns", "nav_ack_ns"))
        require(type(t) is int and 0 < t <= len(trajectory)*TICK and t % TICK == 0 and t >= last,
                "invalid feedback clock")
        last = t
        q = trajectory[t//TICK-1]
        scenes.add(event["scene"])
        require(event["sync_nav"] is True and same_pose(event["entity_xyyaw"], (q["x"], q["y"], q["yaw"]))
                and all(type(n) is int and (n == -1 or 0 < n <= t and n % TICK == 0) for n in (ack,source))
                and type(event["waypoint"]) is int and event["waypoint"] >= 0, "bad feedback pose/source")
        if "source_version" in event:
            require(type(event["source_version"]) is int and event["source_version"]*TICK == source == ack,
                    "wrong feedback source version")
        if not per_stamp[t]:
            require((event["state"],event["reason"],source,ack) ==
                    (q["state"],q["reason"],q["source_plan_ns"],q["nav_ack_ns"]),
                    f"missing or inconsistent readback feedback at {t}")
            if strict and t > TICK:
                require(event.get("source_version") == q["source_version"], "missing issued feedback version")
        per_stamp[t] += 1
        states[event["state"]] += 1
    require(len(scenes) == 1 and len(per_stamp) == len(trajectory), "missing execution feedback")
    return dict(execution_count=len(events), execution_states=dict(states), scene=next(iter(scenes)),
                events_per_stamp_histogram={str(k):n for k,n in sorted(Counter(per_stamp.values()).items())})


def inspect_messages(records, trajectory, statuses, *, strict):
    """Check decoded payloads against an independent list of accepted verdicts."""
    seen = {topic:set() for topic in TOPICS}
    events, event_bodies, routes = [], [], {}
    nav_hash = None
    for topic, t, raw in records:
        require(topic in TOPICS and type(t) is int and t % TICK == 0 and 0 < t <= len(trajectory)*TICK,
                "bad wire topic or time")
        v = t//TICK
        require(topic == EXEC or v not in seen[topic], "duplicate command message")
        seen[topic].add(v)
        if topic == PATH:
            routes[v] = read_path(raw, t)
            continue
        obj, body = text_message(raw)
        require(obj["stamp_ns"] == t, "index and CDR clocks disagree")
        if topic == EXEC:
            events.append(obj)
            event_bodies.append(body)
            continue
        require(v <= len(statuses), "wire command without matching status")
        if topic == NAV:
            require(same_record(obj, statuses[v-1]), f"wire NAV differs from accepted status v{v}")
            if v == len(statuses):
                nav_hash = sha256(body).hexdigest()
        else:
            require(same_record(obj, {k:statuses[v-1][k] for k in ACTION_KEYS}), f"actions differ from NAV v{v}")
    required = set(range(1,len(statuses)+1))
    require(seen[NAV] == seen[PATH] == required and seen[ACTIONS] <= required, "missing NAV or Path")
    missing = sorted(required-seen[ACTIONS])
    summary = dict(commands=len(statuses), action_count=len(seen[ACTIONS]), missing_action_versions=missing,
                   last_nav_text_sha256=nav_hash, **controls(trajectory, statuses, routes, embedded=strict),
                   **feedback(events, trajectory, strict=strict))
    return summary, event_bodies


def archived(folder, index):
    with ZipFile(folder/"wire.zip") as archive:
        entries = index["messages"]
        require([e["name"] for e in entries] == archive.namelist(), "wrong wire member list/order")
        prev = 0
        for e in entries:
            seq, topic = e["seq"], e["topic"]
            require(type(seq) is int and seq > prev and type(e["received_ns"]) is int and e["received_ns"] > 0
                    and e["name"] == f"{seq:08d}/{topic.rsplit('/',1)[-1]}.cdr", "bad wire sequence/name")
            prev = seq
            yield topic, e["stamp_ns"], payload(archive,e)


def check_published(stream, bodies):
    for n, body in enumerate(bodies, 1):
        require(stream.readline() == body+b"\n", f"published feedback mismatch at event {n}")
    require(not stream.read(1), "published feedback tail missing from wire")


def audit_wire(folder, trajectory, statuses):
    """Return JSON-safe integrity evidence. No terminal receipt or seal is synthesized."""
    folder = Path(folder)
    index_raw = (folder/"wire.json").read_bytes()
    index = json.loads(index_raw, object_pairs_hook=unique)
    z = folder/"wire.zip"
    size = len(trajectory)
    require(size == len(statuses) == index["count"] == index["expected_count"] and size > 1 and
            index["tick_ns"] == TICK and index["compressed_bytes"] == z.stat().st_size and
            index["sha256"] == digest(z), "wrong wire horizon or ZIP digest")
    summary, bodies = inspect_messages(archived(folder,index), trajectory, statuses, strict=True)
    path = folder/"feedback/published_feedback.jsonl"
    with path.open("rb") as f:
        check_published(f, bodies)
    for topic in TOPICS:
        stamps = [e["stamp_ns"] for e in index["messages"] if e["topic"] == topic]
        missing = set(range(TICK,(size+1)*TICK,TICK))-set(stamps)
        require(index["counts"].get(topic,0) == len(stamps) and index["missing_ns"][topic] == sorted(missing),
                "wire totals inconsistent with messages")
    complete = (index["ready"] is True and index["complete"] is True and not index.get("invalid_packets")
                and index["error"] is None and not index["errors"] and
                not index["loss"] and not summary["missing_action_versions"])
    return dict(complete=complete, **summary, archive_sha256=index["sha256"],
                index_sha256=sha256(index_raw).hexdigest(), published_feedback_sha256=digest(path),
                published_feedback_count=len(bodies))
