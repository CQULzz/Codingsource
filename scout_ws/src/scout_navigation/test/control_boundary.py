"""Compare the offline tracker function against measured Gazebo substeps.

No ROS nodes, publishers, sockets, or control clients are created. Only read
saved CDR poses/paths, recorded audit status and the measured entity trace.
"""
from collections import Counter
from hashlib import sha256
import importlib.util
import json
from math import dist
from pathlib import Path

from check_commands import events, Odometry, Route, String, xytheta
from scout_navigation.motion import advance, angle, name


def verify(folder, next_motion):
    trace = {r["stamp_ns"]:r for r in map(json.loads,(folder/"trajectory.jsonl").read_text().splitlines())}
    counts = Counter()
    max_err = [0.,0.,0.,0.]
    failures=[]
    for ns, messages in events(folder/"observations"):
        status = messages[String]
        pose = xytheta(messages[Odometry].pose.pose)
        route = [xytheta(w.pose) for w in messages[Route].poses]
        before=trace[ns]
        nxt=trace.get(ns+100_000_000)
        if nxt is None:
            counts["no_following_readback"]+=1
            continue
        counts["transitions"] += 1
        errors=[]
        if route:
            assert dist(pose[:2],route[0][:2]) < 1.e-7
            assert abs(angle(pose[2]-route[0][2])) < 1.e-7
            index, d, turn = next_motion(pose,route,1 if len(route)>1 else 0,.6,1.2)
        else:
            index,d,turn=0,0.,0.
        if d or turn:
            if not status["ok"] or not status["word"] or name((d,turn))!=status["word"][0]:
                errors.append("command differs from first authorized action")
            if nxt["nav_ack_ns"]!=ns or nxt["source_plan_ns"]!=ns or nxt["source_version"]!=status["version"]:
                errors.append("missing plan stamp, ack, or version")
            counts[name((d,turn))]+=1
            target=route[index]
            if abs(d)+1.e-8<dist(pose[:2],target[:2]):
                counts["partial_translation"]+=1
            if abs(turn)+1.e-8<abs(angle(pose[2]-target[2])):
                counts["partial_rotation"]+=1
        else:
            counts["stationary"]+=1
        end=advance((*pose,0),(d,turn))
        measured=(nxt["x"],nxt["y"],nxt["yaw"])
        err=[abs(d-nxt["signed_m"]),abs(turn-nxt["turn_rad"]),
             dist(end[:2],measured[:2]),abs(angle(end[2]-measured[2]))]
        max_err=[max(a,b) for a,b in zip(max_err,err)]
        if max(err)>1.e-7:
            errors.append("substep or readback differs")
        if errors:
            failures.append(dict(ns=ns,step=(d,turn),authorization=status["word"][:1],errors=errors,
                                 measured=measured,source_version=nxt["source_version"]))
    return dict(folder=folder.name,steps=counts,failures=failures,
                max_error=dict(zip(("command_m","command_rad","readback_m","readback_rad"),max_err)))


if __name__ == "__main__":
    root=Path(__file__).resolve().parents[3]
    runner=root/"src/scout_sim/scripts/execute_path.py"
    spec=importlib.util.spec_from_file_location("scout_sim_offline",runner)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    dirs=("indoor_raw01","indoor_farwire01","indoor_farwirecmu01","indoor_explorewire01",
          "tunnel_explorewirecmu01")
    samples=[verify(root/"evidence/sim"/d,module.next_motion) for d in dirs]
    print(json.dumps(dict(controller_sha256=sha256(runner.read_bytes()).hexdigest(),
                          speed_m_per_s=.6,turn_rad_per_s=1.2,step_s=.1,samples=samples),indent=2))
