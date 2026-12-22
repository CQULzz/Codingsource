"""Causal off-policy comparison with an archived run. Stop at the first new action."""
import argparse
from hashlib import sha256
import json
from math import dist
from pathlib import Path

from diagnose_prefix import zipped, events, GridMap, Odometry, decode_grid, xytheta
from readers import enumerate_readers
from scanner_contract import archive_calibration
from scout_navigation import lattice as T
from scout_navigation.engine import Engine, check_motion, swept_cells
from scout_navigation.motion import advance, angle, centre
from scout_navigation.terrain import world


def run(folder,profile="probe",update="incremental"):
    rows = events(folder)
    source = folder/"rejection_cdr.zip"
    record = json.loads((folder/"rejection_cdr.json").read_text())
    h = sha256()
    with source.open("rb") as f:
        for chunk in iter(lambda:f.read(1048576),b""):
            h.update(chunk)
    assert h.hexdigest()==record["sha256"]
    first=rows[0]
    e=Engine(",".join(map(str,first["requested_goal"])),sim_prior=True,
             scanner_profile=archive_calibration(folder) if profile=="sensor" else "",
             prefix_profile=profile,search_profile=first["search_profile"],update_profile=update)
    print(json.dumps(dict(protocol="match recorded ROS decisions until the first changed action",
                          archive=h.hexdigest(),source=folder.name,profile=profile,update=update)),flush=True)
    for i,pair in enumerate(zipped(source),1):
        actual=rows[i-1]
        p=decode_grid(pair[GridMap])
        od=pair[Odometry]
        v=od.twist.twist.linear.x
        assert int(p["ns"])==actual["stamp_ns"]==i*100000000 and actual["version"]==i
        e.ingest(p,xytheta(od.pose.pose),gear=(1 if v>0 else -1) if abs(v)>.025 else None)
        new=e.plan()
        m=e.mission
        for k in ("stamp_ns","version","requested_goal","measured_pose","measured_cells",
                  "untraversed_cells","direct","veto","scored","sites","passage_sites","changes"):
            assert json.loads(json.dumps(new[k]))==actual[k],(i,k)
        same=all(json.loads(json.dumps(new[k]))==actual[k] for k in
                 ("word","status","intermediate_target","prefix_source","directional_gates",
                  "swept_support_cells","path_m","at_final_goal"))
        if same:
            print(json.dumps(dict(version=i,same=True,status=new["status"],word=new["word"])),flush=True)
            continue
        assert new["prefix_source"] in ("direction_probe","sensor_probe") and not new["at_final_goal"]
        q=new["probe_proof"]
        assert q["version"]==i and q["measured_start"]==e.measured and e.path[0]==e.measured[:3]
        assert dist(e.path[-1],world(q["end"]))<1.e-8
        assert q["return_word"]==T.invert(e.result["word"])
        back=m.layer.replay(q["end"],q["return_word"],audit=True)
        assert back["ok"] and back["end"][:3]==m.root[:3]
        pose=(*world(back["end"]),back["end"][3])
        for cmd in q["inverse_ingress"]:
            assert check_motion(m.layer,pose,cmd)[0]=="ok"
            pose=advance(pose,cmd)
        assert dist(pose[:2],e.measured[:2])<1.e-8 and abs(angle(pose[2]-e.measured[2]))<1.e-8
        readers=set()
        cells=swept_cells(e.path,e.word,readers)
        independent=set()
        for a,b,c in zip(e.path,e.path[1:],e.word):
            independent.update(enumerate_readers(a,b,c))
        assert independent==readers, (independent-readers, readers-independent)
        assert all(c in m.layer.support and c not in m.veto for c in cells)
        assert all(c[:2] in m.layer.support and centre(c) in m.layer.support for c in readers)
        assert m.layer.gates(independent)[0]=="ok"
        def select(row):
            return {k:row.get(k) for k in ("version","status","word","path_m","measured_pose",
                 "intermediate_target","prefix_source","detour_proof","probe_proof","swept_support_cells",
                 "swept_measured_cells","swept_prior_cells","directional_gates","prior_gates",
                 "swept_hard_cells","swept_unsupported_cells","gate_margin","at_final_goal","stats")}
        print(json.dumps(dict(version=i,same=False,original=select(actual),proposed=select(new),
                              path=e.path,return_check=back),allow_nan=False),flush=True)
        return
    raise ValueError("no different decision in this archive")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--profile",default="probe",choices=("probe","sensor"))
    p.add_argument("--update",default="incremental",choices=("full","incremental"))
    a=p.parse_args()
    run(a.folder,a.profile,a.update)
