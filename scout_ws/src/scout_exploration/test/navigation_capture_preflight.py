"""Exercise the staged raw callbacks with existing four77 bytes. No DDS or planning.

The transient output is a replay fixture, never a substitute consumer archive.
"""
from collections import OrderedDict
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import ModuleType, SimpleNamespace
from zipfile import ZipFile
from time import sleep

from navigation_capture_v31 import (BASE, NAV, HT, ODOM, TICK, audit, observer, overlay, payload,
                                     read, receipts, require, same_pose, stage)

TRIALS=Path("/mnt/data/scout_research_20261219/sim77_four")


def replay():
    import rclpy.utilities
    require(rclpy.utilities.g_default_context is None,"unexpected ROS initialization")
    files=overlay()
    sys.path.insert(0,str(BASE/"src/scout_navigation"))
    import scout_navigation
    require(Path(scout_navigation.__file__).resolve().is_relative_to(BASE),"wrong navigation copy")
    for name in ("planner_sink","node"):
        fullname="scout_navigation."+name
        mod=ModuleType(fullname)
        mod.__package__="scout_navigation"
        sys.modules[fullname]=mod
        exec(compile(files[NAV+name+".py"],name+".py","exec"),mod.__dict__)
    base=TRIALS/"t119_baseline_first01"
    lost=TRIALS/"t119_direct_hybrid_first01"
    track=receipts(base)
    other=receipts(lost)
    try:
        observer(lost,other)
    except ValueError as exc:
        require(str(exc)=="rejection_cdr missing executed input versions [13]","wrong negative control")
        negative=str(exc)
    else:
        raise ValueError("missed v13 gap")
    checked=[]
    def ingest(packet,pose,gear):
        i=len(checked)
        require(packet["ns"]==(i+1)*TICK and same_pose(pose,track[i]["odom_xyyaw"]),"callback decoding")
        checked.append(packet["ns"])
    def reject(exc):
        raise exc
    class JoinOnly:
        grid,odom,join=mod.Planner.grid,mod.Planner.odom,mod.Planner.join
        publish=lambda self: None
    node=JoinOnly()
    node.reject=reject
    node.maps,node.odoms=OrderedDict(),OrderedDict()
    node.last,node.frame,node.e=-1,"map",SimpleNamespace(ingest=ingest)
    with TemporaryDirectory(prefix="scout_navigation_v31_") as work:
        tmp=Path(work)
        node.capture=mod.PlannerSink(tmp,1501)
        pairs=read(base/"rejection_cdr.json")["frames"]
        with ZipFile(base/"rejection_cdr.zip") as z:
            for i in range(1,len(track)):
                pair=pairs[str(i*TICK)]
                calls=[(node.grid,HT),(node.odom,ODOM)]
                for cb,topic in (calls if i%2 else reversed(calls)):
                    cb(payload(z,pair[topic]))
                # Offline replay has no controller cadence. Keep at most two queued frames.
                while node.capture._queue.qsize()>2 and not node.capture.error:
                    sleep(.01)
            try:
                node.grid(payload(z,pairs[str(TICK)][HT]))
            except RuntimeError as exc:
                require("stale" in str(exc),"wrong duplicate failure")
            else:
                raise ValueError("duplicate accepted")
        node.capture.count=node.last//TICK
        node.capture.finish()
        require(len(checked)==len(track)-1 and not node.maps and not node.odoms,"callback count")
        res=audit(base,tmp)
    require(rclpy.utilities.g_default_context is None,"unexpected ROS initialization")
    return dict(scope="offline replay fixture only. Historical trials had no consumer capture.",
                source=base.name,callbacks=len(checked),alternate_topic_order=True,duplicate_rejected=True,
                side_vs_replayed_joins=res,negative_source=lost.name,negative_readbacks=len(other),
                negative_failure=negative,overlay=stage(),dds=False,planning=False,published=False)


if __name__=="__main__":
    print(json.dumps(replay(),indent=2,allow_nan=False))
