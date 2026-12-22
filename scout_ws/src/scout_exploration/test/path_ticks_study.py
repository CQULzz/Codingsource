"""Freeze, check or launch one arm of the local Indoor three-policy pilot.

Only the explicit 'run' subcommand starts ROS. Use the archived script from a
clean, common installation for every arm, in the documented order.
"""
import argparse
import fcntl
from hashlib import sha256
from importlib.util import find_spec
import json
import os
from pathlib import Path
import signal
import subprocess
import tarfile
import time

from compare_closed_loop import N, TICK, archive, check, sha


ROOT = Path(__file__).resolve().parents[3]
NAMES = ("rate_path_ticks", "approx_path_ticks", "pair_path_ticks")
PACKAGES = ("scout_bringup", "scout_navigation", "scout_exploration", "scout_perception", "scout_sim")
LAUNCH = ["ros2", "launch", "scout_bringup", "exploration.launch.py", "scene:=indoor",
          "use_sim_time:=true", "domain_id:=77", "rviz:=false", "variance_profile:=cmu",
          "terrain_profile:=flat", "search_profile:=baseline", "sim_step_period:=0.1",
          "sim_nav_timeout:=120.0"]
PROTOCOL = dict(version=1, order=list(NAMES), launch=LAUNCH, entity_frames=N, tick_ns=TICK,
                max_speed_m_s=.6, max_turn_rad_s=1.2, prior_radius_m=3., horizon_ticks=150,
                ports_per_site=2, sites=4, successor_proposals=6, source_receipts=True,
                coverage="unique measured_seen, trapezoid v1..v389, no extrapolation",
                primary="measured_auc_m2s", comparisons=["pair-rate","pair-approx"])
ASSETS = Path("/mnt/data/lzz/Scout_project/home/lzz")
WORLD = ASSETS/"Documents/Codex/2026-12-13/a-b-top1-top6-3/work/night_1215/env/qcap_in_q2/scenario"


def save(path, obj):
    with path.open("x") as f:
        json.dump(obj, f, allow_nan=False, indent=2)
        f.write("\n")


def sources():
    for package in PACKAGES:
        for p in sorted((ROOT/"src"/package).rglob("*")):
            if not p.is_file() or any(x.startswith(".") or x == "__pycache__" for x in p.parts):
                continue
            if "test" in p.parts and package != "scout_exploration":
                continue
            check(not p.is_symlink() and p.stat().st_size < 500_000, "unexpected source: "+str(p))
            yield p


def external():
    # Only hash the assets. Do not archive user data or weights.
    paths = [WORLD/n for n in ("setup.json","scout.world","rays.bin")]
    paths += [ASSETS/"ele_scout_kit_github_20260827/src/ht_traversability_ros2/models/student_best_epoch_weights.pth",
              ASSETS/"TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh/indoor/meshes/indoor.dae"]
    return {str(p.relative_to(ASSETS)):sha(p) for p in paths}


def freeze(folder, *, protocol=PROTOCOL):
    folder.mkdir(parents=True)
    files = list(sources())
    with (folder/"sources.sha256").open("x") as f, tarfile.open(folder/"src.tar.gz","x:gz") as tar:
        for p in files:
            key = str(p.relative_to(ROOT))
            f.write(sha(p)+"  "+key+"\n")
            tar.add(p,arcname=key,recursive=False)
    rev = subprocess.check_output(["git","rev-parse","HEAD"], cwd=ROOT,text=True).strip()
    meta = dict(protocol=protocol, files=len(files), base_head=rev, assets=external(),
                sources_manifest_sha256=archive(folder), archive_sha256=sha(folder/"src.tar.gz"))
    save(folder/"study.json",meta)
    return meta


def verify(folder, installed=False, *, protocol=PROTOCOL):
    meta = json.loads((folder/"study.json").read_text())
    check(meta["protocol"] == protocol and meta["sources_manifest_sha256"] == archive(folder)
          and meta["archive_sha256"] == sha(folder/"src.tar.gz"), "study recipe or archive mismatch")
    check(meta["assets"] == external(), "scenario or weights changed")
    for line in (folder/"sources.sha256").read_text().splitlines():
        expected,name = line.split(None,1)
        check(sha(ROOT/name) == expected, "source changed: "+name)
    if not installed:
        return meta
    from ament_index_python.packages import get_package_prefix
    for name in PACKAGES:
        prefix = ROOT/"install"/name
        check(Path(get_package_prefix(name)).resolve() == prefix, "mixed prefix: "+name)
        if name != "scout_sim":
            mod = Path(find_spec(name).origin).resolve()
            check(mod.is_relative_to(prefix), "wrong Python package: "+name)
            for p in (ROOT/"src"/name/name).glob("*.py"):
                check(sha(p) == sha(mod.parent/p.name), "stale module: "+p.name)
    install = {str(p.relative_to(ROOT)):sha(p) for p in sorted((ROOT/"install").rglob("*"))
               if p.is_file() and "__pycache__" not in p.parts}
    check(install and not any((ROOT/k).is_symlink() for k in install if k.endswith(".py")),
          "an independent non-symlink installation is required")
    return dict(study_sha256=sha(folder/"study.json"), sources_manifest_sha256=meta["sources_manifest_sha256"],
                install_sha256=sha256(json.dumps(install,sort_keys=True).encode()).hexdigest(),
                frame_budget=N, sim_tick_ns=TICK)


def run_once(folder, trial, policy, *, protocol=PROTOCOL):
    env = os.environ.copy()
    check(env.get("ROS_DOMAIN_ID") == "77" and env.get("ROS_LOCALHOST_ONLY") == "1"
          and not env.get("ROS_DISCOVERY_SERVER"), "only local simulator domain 77")
    check(Path(env.get("SCOUT_ASSETS",ASSETS)).resolve() == ASSETS, "unexpected assets")
    env.update(RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", PYTHONDONTWRITEBYTECODE="1",
               OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1", NUMEXPR_NUM_THREADS="1",
               OMP_NUM_THREADS="1", SCOUT_SIM_TRACE_RECEIPTS="1")
    build = verify(folder,True,protocol=protocol)
    trial.mkdir(parents=True,exist_ok=True)
    lock = (ROOT/"sim77.lock").open("a")
    fcntl.flock(lock.fileno(),fcntl.LOCK_EX | fcntl.LOCK_NB)
    order = protocol["order"]
    for earlier in order[:order.index(policy)]:
        check((trial/earlier/"result.json").is_file(),"missing preceding arm: "+earlier)
        same = json.loads((trial/earlier/"build.json").read_text())
        check(same == dict(build,policy=earlier),"changed build or protocol")
    dst = trial/policy
    dst.mkdir()
    env["SCOUT_SIM_EVIDENCE"] = str(dst/"feedback")
    cmd = LAUNCH+["policy:="+policy,"record:="+str(dst/"audit.jsonl")]
    save(dst/"cmd.json",cmd)
    save(dst/"build.json",dict(build,policy=policy))
    trace = dst/"feedback/trajectory.jsonl"
    start = progress = time.monotonic()
    count = offset = 0
    reason = "launch_exited"
    with (dst/"launch.log").open("xb") as log:
        launch = subprocess.Popen(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,
                                  start_new_session=True,env=env)
        try:
            while launch.poll() is None:
                if time.monotonic()-progress > 300:
                    reason = "no_entity_progress"
                    break
                time.sleep(.04)
                if not trace.exists():
                    continue
                with trace.open("rb") as f:
                    f.seek(offset)
                    for raw in f:
                        if not raw.endswith(b"\n"):
                            break
                        offset += len(raw)
                        count += 1
                        step = json.loads(raw)
                        check(step["stamp_ns"] == count*TICK, "missing entity stamp")
                        if count % 30 == 0:
                            print(policy,count,step["odom_xyyaw"],flush=True)
                        progress = time.monotonic()
                if count >= N:
                    reason = "entity_budget"
                    break
        except KeyboardInterrupt:
            reason = "interrupted"
        finally:
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(timeout=40)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid,signal.SIGTERM)
                    launch.wait(timeout=15)
            result = dict(reason=reason,rc=launch.returncode,entity_frames_at_stop=count,
                          elapsed_wall_s=time.monotonic()-start)
            save(dst/"result.json",result)
    if trace.exists():
        with (dst/"sweep.json").open("xb") as f:
            sweep = subprocess.run(["/usr/bin/python3","-B",str(ROOT/"src/scout_sim/scripts/check_sweep.py"),
                                    str(trace.parent/"gazebo_mesh.f64"),str(trace)],stdout=f,env=env)
        result["sweep_rc"] = sweep.returncode
    print(json.dumps(result),flush=True)
    return int(reason != "entity_budget" or count != N or launch.returncode != 0 or result.get("sweep_rc") != 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode",required=True)
    for mode in ("freeze","verify","check-install","run"):
        command = sub.add_parser(mode)
        command.add_argument("study",type=Path)
        if mode == "run":
            command.add_argument("trial",type=Path)
            command.add_argument("policy",choices=NAMES)
    args = parser.parse_args()
    folder = args.study.resolve()
    if args.mode == "run":
        raise SystemExit(run_once(folder,args.trial.resolve(),args.policy))
    print(json.dumps(freeze(folder) if args.mode == "freeze" else
                     verify(folder,args.mode=="check-install"),indent=2))
