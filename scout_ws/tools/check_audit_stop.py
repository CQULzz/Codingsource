#!/usr/bin/env python3
"""Interrupt an isolated audit subscription as it takes a recorded GridMap."""
import argparse
from hashlib import sha256
import importlib.util
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time
import zipfile

import rclpy
from grid_map_msgs.msg import GridMap
from rclpy.executors import Executor
from rclpy.qos import DurabilityPolicy, QoSProfile


def receiver(module, path, topic, fd, inject):
    spec = importlib.util.spec_from_file_location("audit_under_test", module)
    audit = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(audit)
    take = Executor._take_subscription

    def observed_take(self, subscription):
        if subscription.msg_type is GridMap:
            # The parent can now deliver SIGINT during the real C++ conversion.
            os.write(fd, b"T")
            if inject:
                raise RuntimeError("audit test: ordinary conversion failure")
        return take(self, subscription)

    Executor._take_subscription = observed_take
    sys.argv = ["audit", "--ros-args", "-r", "/scout/ht:=" + topic, "-p", "output_file:=" + str(path)]
    audit.main()


def trial(node, module, payload, out, tag, mode, pause):
    topic = "/scout_audit_test/p%d/%s" % (os.getpid(), tag)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(GridMap, topic, qos)
    event, log = out / (tag + ".jsonl"), out / (tag + ".log")
    rd, wr = os.pipe()
    args = [sys.executable, "-B", __file__, "--receiver", str(module), str(event),
            topic, str(wr), mode]
    with log.open("xb") as console:
        proc = subprocess.Popen(args, pass_fds=(wr,), stdout=console, stderr=subprocess.STDOUT)
        os.close(wr)
        try:
            deadline = time.monotonic() + 12
            while not pub.get_subscription_count() and proc.poll() is None and time.monotonic() < deadline:
                time.sleep(.01)
            if pub.get_subscription_count() != 1:
                raise RuntimeError(f"Expected one isolated subscriber, see {log}")
            pub.publish(payload)
            if not select.select([rd], [], [], 10)[0] or os.read(rd, 1) != b"T":
                raise RuntimeError(f"Missing take_message event, see {log}")
            if mode != "error":
                if pause:
                    time.sleep(pause)
                proc.send_signal(signal.SIGINT if mode == "int" else signal.SIGTERM)
            proc.wait(timeout=8)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            os.close(rd)
            node.destroy_publisher(pub)
    text = log.read_text()
    rows = [json.loads(row) for row in event.read_text().splitlines()]
    return dict(tag=tag, mode=mode, delay_s=pause, returncode=proc.returncode, rows=len(rows),
                stamp_ns=rows[0].get("stamp_ns") if rows else None,
                converted=bool(rows and rows[0].get("all_eight_valid")),
                historical_exception="RuntimeError: Unable to convert call argument" in text,
                injected_exception="RuntimeError: audit test: ordinary conversion failure" in text)


def main():
    if os.environ.get("ROS_DOMAIN_ID") != "85" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("Use local audit domain 85")
    if os.environ.get("ROS_DISCOVERY_SERVER"):
        raise SystemExit("Disable remote discovery for an isolated test")
    if sys.argv[1:2] == ["--receiver"]:
        receiver(*sys.argv[2:5], int(sys.argv[5]), sys.argv[6] == "error")
        return
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="directory containing rejection_cdr.zip and manifest")
    parser.add_argument("output", type=Path, help="new directory for isolated test evidence")
    parser.add_argument("--previous", type=Path, help="pre-fix audit.py from an earlier installation")
    args = parser.parse_args()
    root, out = args.source, args.output
    out.mkdir(parents=True, exist_ok=False)
    meta = json.loads((root / "rejection_cdr.json").read_text())
    stamp = max(map(int, meta["frames"]))
    frame = meta["frames"][str(stamp)]["/scout/ht"]
    with zipfile.ZipFile(root / "rejection_cdr.zip") as z:
        payload = z.read(frame["name"])
    if sha256(payload).hexdigest() != frame["sha256"]:
        raise ValueError("Archived GridMap SHA-256 mismatch")
    from scout_bringup import audit
    current = Path(audit.__file__).resolve()
    report = dict(stamp_ns=stamp, input_sha256=frame["sha256"], size_bytes=len(payload),
                  current_sha256=sha256(current.read_bytes()).hexdigest(), trials=[])
    rclpy.init()
    node = rclpy.create_node("scout_audit_stop_probe")
    try:
        if args.previous:
            report["previous_sha256"] = sha256(args.previous.read_bytes()).hexdigest()
            for i, delay in enumerate((0, .00025, .0005, .001, .002)):
                row = trial(node, args.previous, payload, out, f"previous_{i}", "int", delay)
                report["trials"].append(row)
                if row["historical_exception"]:
                    break
        for i, mode in enumerate(("int", "int", "term", "error")):
            delay = (0, .0005, .00025, 0)[i]
            row = trial(node, current, payload, out, f"current_{i}", mode, delay)
            report["trials"].append(row)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    report["passed"] = all(
        r["returncode"] != 0 and r["injected_exception"] if r["mode"] == "error"
        else r["returncode"] == 0 and r["rows"] == 1 and r["converted"] and r["stamp_ns"] == stamp
        for r in report["trials"] if r["tag"].startswith("current_"))
    (out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
