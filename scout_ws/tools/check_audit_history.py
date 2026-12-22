#!/usr/bin/env python3
"""Exercise the real GridMap subscription with two local, independently scheduled readers."""
from argparse import ArgumentParser
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time

from grid_map_msgs.msg import GridMap
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import get_rmw_implementation_identifier
from rclpy.qos_event import SubscriptionEventCallbacks

from scout_bringup import audit


def own_drops():
    # Match only socket inodes owned by this process. No addresses or traffic
    # from other participants are recorded.
    own = set()
    for path in Path("/proc/self/fd").iterdir():
        try:
            ref = os.readlink(path)
        except FileNotFoundError:
            continue
        if ref.startswith("socket:["):
            own.add(ref[8:-1])
    rows = [s.split() for s in Path("/proc/self/net/udp").read_text().splitlines()[1:]]
    return sum(int(parts[-1]) for parts in rows if parts[9] in own)


def receiver(topic, output, mode, pause_ns, duration):
    # Keep the production deserializer, event calculation, subscription depth
    # and executor intact. Isolate all topics from every live Scout session.
    subscribe = audit.Audit.create_subscription
    report = audit.Audit.report

    lost, track = [], []
    def scoped(self, typ, name, *args, **kwargs):
        if typ is GridMap:
            kwargs["event_callbacks"] = SubscriptionEventCallbacks(
                message_lost=lambda status: lost.append(int(status.total_count)))
        return subscribe(self, typ, topic + name, *args, **kwargs)

    shutdown = audit.Audit.destroy_node
    def finish(self):
        stats = dict(socket_drops_at_shutdown=own_drops(), history=track, message_lost_totals=lost)
        Path(output).with_suffix(".transport.json").write_text(json.dumps(stats, indent=2) + "\n")
        return shutdown(self)

    audit.Audit.destroy_node = finish

    def write(self, name, msg):
        report(self, name, msg)
        track.append(dict(stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                          socket_drops=own_drops()))
        if name != "ht" or msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec != pause_ns:
            return
        if mode == "callback":
            # No executor progress. The DDS receive thread is still scheduled.
            time.sleep(duration)

    audit.Audit.create_subscription = scoped
    audit.Audit.report = write
    sys.argv = ["audit", "--ros-args", "-p", "output_file:=" + output]
    audit.main()


def original(root, start=40, end=45):
    import numpy as np
    from std_msgs.msg import Header
    from rclpy.serialization import serialize_message
    from scout_perception.messages import grid
    log = (root / "replay.log").read_text().splitlines()
    timing = {}
    for line in log:
        if "[scout_perception]: {" in line:
            obj = json.loads(line.split("[scout_perception]: ", 1)[1])
            if "process_publish_ms" in obj:
                timing[obj["ns"]] = float(re.search(r"\[(\d+\.\d+)\]", line)[1])
    packets, digest = {}, {}
    for row in map(json.loads, (root / "capture.jsonl").read_text().splitlines()):
        number = row.get("frame", 0)
        if start <= number <= end:
            path = root / "registered" / f"frame_{number:04}.npz"
            if sha256(path.read_bytes()).hexdigest() != row["npz_sha256"]:
                raise ValueError(f"Archive mismatch at {number}")
            with np.load(path) as data:
                packet = dict(data)
            ns = int(packet["ns"])
            h = Header(frame_id="map")
            h.stamp.sec, h.stamp.nanosec = divmod(ns, 10**9)
            payload = serialize_message(grid(h, packet))
            digest[number] = sha256(payload).hexdigest()
            if digest[number] != row["grid_sha256"] or ns != row["ns"]:
                raise ValueError(f"Reconstructed CDR differs at {number}")
            packets[number] = (ns, timing[ns], payload)
    if list(packets) != list(range(start, end + 1)):
        raise ValueError("Incomplete source window")
    observed = {r["stamp_ns"] for r in map(json.loads, (root/"replay.jsonl").read_text().splitlines())
                if r.get("topic") == "ht"}
    missing = [k for k, (stamp, _, _) in packets.items() if stamp not in observed]
    return packets, {"sha256": digest, "original_missing": missing,
                     "bytes_per_grid": [len(v[2]) for v in packets.values()]}


def trial(node, packets, out, tag, mode, depth):
    base = f"/audit_history/p{os.getpid()}/{tag}"
    pub = node.create_publisher(GridMap, base + "/scout/ht",
                                QoSProfile(depth=depth, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pauses = []
    paths = {}
    children = {}
    start = None
    precondition = True
    sends = []
    # Pause one reader for the v42 transmission. Resume before v43.
    hold = packets[42][1] - packets[41][1] + .125
    timer = None

    def resume():
        subject = children["test"]
        if subject.poll() is None:
            subject.send_signal(signal.SIGCONT)
            pauses.append(round(time.monotonic() - start, 6))

    try:
        for name, behavior in (("test", mode), ("reference", "normal")):
            paths[name] = out / (tag + "_" + name + ".jsonl")
            with paths[name].with_suffix(".log").open("xb") as log:
                cmd = [sys.executable, "-B", __file__, "--reader", base, str(paths[name]),
                       behavior, str(packets[41][0]), str(hold)]
                children[name] = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
        end = time.monotonic() + 12.
        while pub.get_subscription_count() != 2 and time.monotonic() < end:
            time.sleep(.01)
        if pub.get_subscription_count() != 2:
            raise RuntimeError(f"Expected two private readers. Inspect {out}")
        time.sleep(.18)
        start = time.monotonic()
        for version, (ns, emit, payload) in packets.items():
            time.sleep(max(0., start + emit - packets[40][1] - time.monotonic()))
            begin = time.monotonic()
            pub.publish(payload)
            sends.append(dict(version=version, stamp=ns, sent=round(begin-start, 6),
                              publish_ms=round((time.monotonic()-begin)*1e3, 3)))
            if version <= 41:
                # Establish a real two-reader prefix before testing loss. Log
                # each actual send time, including any initialization delay.
                deadline = time.monotonic() + .19
                while any(len(path.read_text().splitlines()) < version-39 for path in paths.values()):
                    if time.monotonic() > deadline:
                        precondition = False
                        break
                    time.sleep(.005)
            if version == 41 and mode == "process":
                # Only the private test process is stopped. Keep its DDS reader,
                # participant and subscription matched throughout the trial.
                subject = children["test"]
                subject.send_signal(signal.SIGSTOP)
                pid, status = os.waitpid(subject.pid, os.WUNTRACED)
                if pid != subject.pid or not os.WIFSTOPPED(status):
                    raise RuntimeError("Failed to confirm test reader scheduling hold")
                pauses.append(round(time.monotonic()-start, 6))
                timer = threading.Timer(hold, resume)
                timer.start()
        time.sleep(1.2)
    finally:
        if timer:
            timer.cancel()
            timer.join()
        for proc in children.values():
            if proc.poll() is None:
                proc.send_signal(signal.SIGCONT)
                proc.send_signal(signal.SIGINT)
        for proc in children.values():
            try:
                proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        node.destroy_publisher(pub)
    by_stamp = {x[0]: i for i,x in packets.items()}
    result = {"trial": tag, "writer_depth": depth, "reader_depth": 8, "condition": mode,
              "scheduled_hold_s": hold if mode != "normal" else 0., "process_hold_s": pauses,
              "paired_before_pause": precondition, "sent": sends, "readers": {}}
    for role, path in paths.items():
        data = [json.loads(s) for s in path.read_text().splitlines()]
        seen = [by_stamp[x["stamp_ns"]] for x in data if x["topic"] == "ht"]
        if seen != sorted(set(seen)) or not all(row.get("all_eight_valid") for row in data):
            raise RuntimeError(f"Invalid subscription output: {path}")
        result["readers"][role] = dict(exit=children[role].returncode, seen=seen,
                                       transport=json.loads(path.with_suffix(".transport.json").read_text()),
                                       missing=sorted(set(packets)-set(seen)))
    return result


def writer_memory(root, depth):
    """Isolate transient-local writer memory from other participants and frame loading."""
    packets, _ = original(root, 38, 47)
    def rss():
        return int(re.search(r"VmRSS:\s+(\d+)", Path("/proc/self/status").read_text())[1])
    rclpy.init(args=[])
    node = rclpy.create_node("scout_audit_writer_memory")
    try:
        topic = f"/audit_history/p{os.getpid()}/private_memory"
        pub = node.create_publisher(GridMap, topic, QoSProfile(
            depth=depth, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        time.sleep(.2)
        values = [rss()]
        for ns, _, payload in packets.values():
            if pub.get_subscription_count():
                raise RuntimeError("Unexpected subscriber in the writer-only test")
            pub.publish(payload)
            time.sleep(.05)
            values.append(rss())
        print(json.dumps(dict(writer_depth=depth, rss_kib=values,
                              after_10_minus_first_kib=values[-1] - values[1])))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    if os.getenv("ROS_DOMAIN_ID") != "85" or os.getenv("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("Use isolated localhost domain 85")
    if os.getenv("ROS_DISCOVERY_SERVER") or os.getenv("CYCLONEDDS_URI"):
        raise SystemExit("Clean local discovery required")
    if sys.argv[1:2] == ["--writer"]:
        writer_memory(Path(sys.argv[2]), int(sys.argv[3]))
        return
    if sys.argv[1:2] == ["--reader"]:
        receiver(*sys.argv[2:5], int(sys.argv[5]), float(sys.argv[6]))
        return
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--repeats", type=int, choices=range(1, 6), default=2)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=False, parents=True)
    packets, source = original(args.recording)
    report = {"scope": "Registered real grids. Deliberate reader scheduling holds, no GPU or control. "
                       "Demonstrates failure modes only. The historical cause is not directly observed.",
              "rmw": get_rmw_implementation_identifier(), "source": source,
              "audit_sha256": sha256(Path(audit.__file__).read_bytes()).hexdigest(), "trials": []}
    report["writer_only"] = [json.loads(subprocess.check_output(
        [sys.executable, "-B", __file__, "--writer", str(args.recording), str(depth)]))
        for depth in (1, 8)]
    (args.output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    rclpy.init(args=[])
    node = rclpy.create_node("scout_audit_history_test")
    try:
        for k in range(args.repeats):
            for mode, depth in (("normal", 1), ("normal", 8), ("callback", 1), ("callback", 8),
                                ("process", 1), ("process", 8)):
                tag = f"run{k}_{mode}_{depth}"
                result = trial(node, packets, args.output, tag, mode, depth)
                report["trials"].append(result)
                (args.output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
                print(tag, {k: (v["missing"], v["transport"]["socket_drops_at_shutdown"])
                            for k, v in result["readers"].items()}, flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
