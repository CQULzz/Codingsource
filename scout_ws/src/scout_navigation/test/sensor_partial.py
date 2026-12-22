"""Controller-equivalent continuation only while actual movement matches the recording."""
import importlib.util
import json
from math import dist
from pathlib import Path
from zipfile import ZipFile
from hashlib import sha256
from rclpy.serialization import deserialize_message
from diagnose_prefix import events,GridMap,Odometry,decode_grid,xytheta
from probe_boundary import rebuild
from scanner_contract import archive_calibration
from scout_navigation import lattice as T
from scout_navigation.engine import Engine,ingress,check_motion,swept_cells
from scout_navigation.roadmap import Roadmap
from scout_navigation.detour import Detours
from scout_navigation.motion import measured_sweep,advance,angle
from scout_navigation.terrain import Layer
from scout_navigation.storage import SIZE
from scout_navigation.storage import record_footprint,update_undriven


def frozen_suffix(e,controller):
    """Test only the held-map controller contract. Never ingest a later measurement."""
    m=e.mission
    stamp=m.ns
    target=e.path[-1]
    start=e.measured
    actions=[]
    margin=1.
    initial=e.word
    # Verify a measured translation error and the wrong rotation direction are rejected.
    i,ds,w=controller(start[:3],e.path,1,.6,1.2)
    assert i>1 and ds==0. and w
    e.measured=(start[0]+.004,*start[1:])
    assert e._remaining() is None
    e.measured=advance(start,(0.,-w))
    assert e._remaining() is None
    e.measured=advance(start,(ds,w))
    e.prefix_source="direction_probe"
    assert e._remaining() is None
    e.prefix_source="sensor_probe"
    assert e._remaining() is not None
    e.measured=start
    readers=set()
    cells=swept_cells(e.path,e.word,readers)
    controls=[]
    for field,(x,y) in (("scored",min(readers)[:2]),("direct",min(cells))):
        assert (x,y) not in m.prior
        array=m.tiles[x//SIZE,y//SIZE][field]
        assert array[y%SIZE,x%SIZE]
        try:
            array[y%SIZE,x%SIZE]=False
            m.layer=Layer(m)
            e.measured=advance(start,(ds,w))
            assert e._remaining() is None
            controls.append(dict(removed=field,xy=(x,y),rejected=True))
        finally:
            e.measured=start
            array[y%SIZE,x%SIZE]=True
            m.layer=Layer(m)
    while e.word:
        assert len(actions)<1000 and m.ns==stamp
        i,ds,w=controller(e.measured[:3],e.path,1,.6,1.2)
        assert ds or w
        gate=check_motion(m.layer,e.measured,(ds,w))
        assert gate[0]=="ok"
        pose=advance(e.measured,(ds,w))
        back=check_motion(m.layer,pose,(-ds,-w))
        assert back[0]=="ok"
        margin=min(margin,gate[2],back[2])
        actions.append((i,ds,w))
        e.measured=pose
        rechecked=e._remaining()
        assert rechecked is not None,(pose,e.word)
        e.path,e.word,_=rechecked
        checked=set()
        touched=swept_cells(e.path,e.word,checked)
        assert all(q in m.layer.support for q in touched) and m.layer.gates(checked)[0]=="ok"
    assert dist(target[:2],e.measured[:2])<1.e-8 and abs(angle(target[2]-e.measured[2]))<1.e-8
    return dict(kind="fixed_map_regression_only",stamp_ns=stamp,word=initial,
                expected_end=target,calculated_end=e.measured,controls=controls,
                wrong_rotation_rejected=True,offset_rejected=True,legacy_loses_suffix=True,
                step_count=len(actions),steps=actions,min_step_margin=margin)


def compare(root,folder,version):
    runner=root/"src/scout_sim/scripts/execute_path.py"
    spec=importlib.util.spec_from_file_location("scout_sim_offline",runner)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    rs=events(folder)
    r=rs[version-1]
    assert r.get("probe_proof") and r["version"]==version
    trace=list(map(json.loads,(folder/"trajectory.jsonl").read_text().splitlines()))
    m,p,row,digest=rebuild(folder,version)
    e=Engine(",".join(map(str,r["requested_goal"])),sim_prior=True,prefix_profile="sensor",
             scanner_profile=archive_calibration(folder))
    e.mission=m
    e.detours=Detours(e.goal)
    for status in rs[:version]:
        if status.get("detour_proof"):
            e.detours.dead_ends.update(map(tuple,status["detour_proof"]["avoided_stops"]))
    prev=None
    for old in rs[:version]:
        pose=old["measured_pose"][:3]
        record_footprint(e.driven_tiles,measured_sweep(prev,pose))
        prev=pose
        e.trajectory.append(tuple(pose))
    e.untraversed_cells=update_undriven(m.tiles,e.driven_tiles)
    e.measured=tuple(r["measured_pose"])
    e.gear_source="unknown"
    e.bridge,e.why=ingress(m.layer,e.measured)
    e.graph=Roadmap(m)
    manifest=json.loads((folder/"rejection_cdr.json").read_text())
    print(json.dumps(dict(archive=digest,controller_sha256=sha256(runner.read_bytes()).hexdigest(),
             scope="no post-divergence observations; next sensed motion must match the controller prediction")),flush=True)
    with ZipFile(folder/"rejection_cdr.zip") as z:
        for i in range(version,len(rs)):
            r=rs[i-1]
            if i>version:
                pair={}
                for key,cls in (("ht",GridMap),("odom",Odometry)):
                    item=manifest["frames"][str(i*100000000)]["/scout/"+key]
                    buf=z.read(item["name"])
                    assert sha256(buf).hexdigest()==item["sha256"]
                    pair[key]=deserialize_message(buf,cls)
                p=decode_grid(pair["ht"])
                pose=xytheta(pair["odom"].pose.pose)
                e.ingest(p,tuple(pose),gear=(r["measured_pose"][3] or None))
            new=e.plan()
            assert new["stamp_ns"]==r["stamp_ns"] and new["untraversed_cells"]==r["untraversed_cells"]
            if e.path:
                idx,ds,dyaw=module.next_motion(e.measured[:3],e.path,1 if len(e.path)>1 else 0,.6,1.2)
            else:
                idx,ds,dyaw=0,0.,0.
            observed=trace[i]
            assert observed["source_status"]==r
            action=(observed["signed_m"],observed["turn_rad"])
            same=abs(action[0]-ds)<1.e-8 and abs(action[1]-dyaw)<1.e-8
            gate=check_motion(m.layer,e.measured,(ds,dyaw))
            assert gate[0]=="ok"
            print(json.dumps(dict(version=i,word=e.word,profile=new["prefix_source"],
                        actual=action,predicted=(ds,dyaw),index=idx,same=same,gate=gate,
                        return_proof=new["probe_proof"],margin=new["gate_margin"],target=new["intermediate_target"],
                        changes=new["changes"]),allow_nan=False),flush=True)
            if not same:
                if new["prefix_source"]=="sensor_probe" and idx>1:
                    print(json.dumps(frozen_suffix(e,module.next_motion),allow_nan=False),flush=True)
                return
    raise ValueError("no divergence before the end of the archive")


if __name__=="__main__":
    from argparse import ArgumentParser
    p=ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--version",required=True,type=int)
    a=p.parse_args()
    compare(Path.cwd(),a.folder,a.version)
