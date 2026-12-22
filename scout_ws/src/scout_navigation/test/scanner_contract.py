"""Verify the two planar AEDE spinning-laser origin tables used by this workspace."""
from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path
import numpy as np
from scout_navigation.observation import AXIS_X,BEAM_RADIUS

TABLE = "2c23448f0b76b82a23192e37f937ca354947a983afbfa617fb1b8e8486b86662"
SCENES = {"indoor":"qcap_in_q2", "tunnel":"longthrough_tu_a1"}
ARCHIVE = Path("/mnt/data/lzz/Scout_project/home/lzz")
LAYOUT = np.dtype([("id","<u4"), ("offset","<u4"), ("o","<f8",3), ("d","<f8",3)])


def archive_calibration(folder):
    cmd=json.loads((folder/"cmd.json").read_text())
    args={k:v for k,v in (s.split(":=",1) for s in cmd if ":=" in s)}
    if (cmd[:4]!=["ros2","launch","scout_bringup","navigation.launch.py"]
            or args.get("scene") not in SCENES or args.get("goal","") in ("", "auto")):
        raise ValueError("requires a planar AEDE navigation archive with a specified goal")
    check(Path(args.get("sim_archive",ARCHIVE)),args["scene"])
    return "aede_planar_helios"


def check(archive,scene):
    source=archive/"Documents/Codex/2026-12-13/a-b-top1-top6-3/work/night_1215/env"/SCENES[scene]/"scenario"
    meta=json.loads((source/"setup.json").read_text())
    table=(source/"rays.bin").read_bytes()
    digest=sha256(table).hexdigest()
    if meta["original_scene"]!=scene or meta["table"]!=digest or digest!=TABLE:
        raise ValueError("unexpected spinning-laser table")
    rays=np.frombuffer(table,dtype=LAYOUT)
    pos=rays["o"]
    radius=np.hypot(pos[:,0]-AXIS_X,pos[:,1])
    assert len(rays)==48845 and np.isfinite(pos).all()
    assert np.allclose(radius,BEAM_RADIUS,atol=1.e-10,rtol=0)
    assert np.allclose(pos[:,2],.84849,atol=1.e-10,rtol=0)
    return dict(scene=scene,sha256=digest,count=len(rays),min_xyz=pos.min(0).tolist(),
                max_xyz=pos.max(0).tolist(),axis_xyz=[AXIS_X,0.,.84849],
                radius_range_m=[float(radius.min()),float(radius.max())])


if __name__=="__main__":
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("--archive",type=Path,default=ARCHIVE)
    args=parser.parse_args()
    print(json.dumps([check(args.archive,s) for s in SCENES],indent=2))
