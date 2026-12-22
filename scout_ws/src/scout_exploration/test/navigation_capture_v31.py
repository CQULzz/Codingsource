"""Four77-only overlay and post-run observation check. No DDS, launch or controller.

The executor's acknowledgement count is authoritative, not the number of writes.
The last body pose can be followed by an unexecuted additional planner join.
"""
from argparse import ArgumentParser
from hashlib import sha256
from importlib.util import module_from_spec, spec_from_file_location
import json
from pathlib import Path
from zipfile import ZipFile

from tunnel_observations import (HT, ODOM, TICK, check_odom, digest, index_frames, measured,
                                 payload, require, same_pose, unique)

WS = Path(__file__).resolve().parents[3]
BASE = WS/"evidence/navigation/four77/source"
EVIDENCE = WS/"evidence/exploration"
TOOLS = EVIDENCE/"tunnel120_v3_1/build_frozen/instrumentation"
NAV = "src/scout_navigation/scout_navigation/"
PUB = "src/scout_perception/scout_perception/node.py"
ORIGINAL = "bda5a041091ec67dc4a87b5a95b665e05ce2a015111b8314eda6600bda10f982"
PIN = {"planner_sink.py":"dc9afc08b61a0f9f76e18f87cf10e6d06e305eb7b3546d8635b08103f3306421",
       "stage_perception.py":"6576743e19424f8046dc6f6a540152d5afc785f5c147939e3d3657d7a200d87e"}


def instrument(name):
    path=TOOLS/name
    require(digest(path)==PIN[name],"different v3.1 instrument "+name)
    spec=spec_from_file_location("registered_"+path.stem,path)
    module=module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def render(path):
    """Instrument exactly the reviewed navigation source. Leave goals and policy unchanged."""
    data=Path(path).read_bytes()
    require(sha256(data).hexdigest()==ORIGINAL,"review changed four77 navigation before overlay")
    code=data.decode()
    changes=[
        ("import json\n","import json\nimport os\nfrom rclpy.serialization import deserialize_message\n"
                         "from .planner_sink import PlannerSink, TICK\n"),
        ("        self.maps, self.odoms =", """        if not self.sim or self.e.mode != 'navigation' or self.context.get_domain_id() != 77:
            raise RuntimeError('requires the four77 simulation study')
        self.capture = PlannerSink(os.environ['SCOUT_CONSUMER_DIR'], 1501)
        self.maps, self.odoms ="""),
        ("self.grid, reliable(3))","self.grid, reliable(3), raw=True)"),
        ("self.odom, reliable(64, not self.sim))","self.odom, reliable(64, not self.sim), raw=True)"),
        ("self.join(msg, self.maps, 3)","self.join(deserialize_message(msg, GridMap), self.maps, 3, bytes(msg))"),
        ("self.join(msg, self.odoms, 160)","self.join(deserialize_message(msg, Odometry), self.odoms, 160, bytes(msg))"),
        ("def join(self, msg, cache, limit):","def join(self, msg, cache, limit, raw):"),
        ("""        if ns <= self.last:
            return
        cache[ns] = msg
        while len(cache) > limit:
            cache.popitem(last=False)""","""        if ns <= self.last or ns in cache or ns <= 0 or ns % TICK or len(cache) >= limit:
            raise RuntimeError('stale, duplicate, off-tick or overflowing navigation input')
        cache[ns] = msg, raw"""),
        ("grid, odom = self.maps.pop(ns), self.odoms.pop(ns)",
         "(grid, raw_ht), (odom, raw_odom) = self.maps.pop(ns), self.odoms.pop(ns)"),
        ("            self.e.ingest(","            self.capture.push(ns, raw_ht, raw_odom)\n            self.e.ingest("),
        ("        node.destroy_node()", """        try:
            # last is the join stamp, independent of the compressor's success.
            # The external audit separately requires all acknowledged controls.
            if 0 < node.last <= 1501*TICK and node.last % TICK == 0:
                node.capture.count = node.last // TICK
            node.capture.finish()
        finally:
            node.destroy_node()""")]
    for before,after in changes:
        require(code.count(before)==1,"wrong hook "+before)
        code=code.replace(before,after)
    compile(code,"node.py","exec")
    return code.encode()


def overlay(base=BASE):
    base=Path(base)
    instrument("planner_sink.py")
    return {NAV+"node.py":render(base/NAV/"node.py"),
            NAV+"planner_sink.py":(TOOLS/"planner_sink.py").read_bytes(),
            PUB:instrument("stage_perception.py").render(base/PUB)}


def stage(dst=None,base=BASE):
    files=overlay(base)
    spec=dict(source=str(base),navigation_source=ORIGINAL,ht_depths=dict(publisher=8,planner=3,observer=24),
              max_executed=1500,max_joined=1501,requires="SCOUT_CONSUMER_DIR",
              files={k:sha256(v).hexdigest() for k,v in files.items()},instrumentation=PIN)
    if dst is not None:
        dst=Path(dst)
        require(dst.resolve().parent==EVIDENCE and dst.name.startswith("nav_capture_") and
                not dst.is_symlink(),"use a new, isolated exploration evidence folder")
        dst.mkdir()
        (dst/"COLCON_IGNORE").touch(exist_ok=False)
        for k,b in files.items():
            p=dst/k
            p.parent.mkdir(parents=True,exist_ok=True)
            with p.open("xb") as f:
                f.write(b)
        with (dst/"overlay.json").open("x") as f:
            print(json.dumps(spec,indent=2),file=f)
    return spec


def read(path):
    return json.loads(path.read_bytes(),object_pairs_hook=unique)


def receipts(folder):
    tr=folder/"feedback/trajectory.jsonl"
    original=tr.read_bytes()
    require(original==(folder/"trajectory.jsonl").read_bytes() and original.endswith(b"\n"),"readback copy differs")
    track=[json.loads(s,object_pairs_hook=unique) for s in original.splitlines()]
    result=read(folder/"result.json")
    n=len(track)-1
    require(1<=n<=1500 and n==result["reports"] and n+1==result["readbacks"] and result["rc"]==0,
            "missing signed interval or failed launch")
    rows=[json.loads(s,object_pairs_hook=unique)["result"] for s in (folder/"receipts.jsonl").read_bytes().splitlines()]
    require(len(rows)==n and track[0]["source_version"] is None and track[0]["source_status"] is None,
            "wrong initial receipt or source count")
    for i,q in enumerate(track):
        require(q["stamp_ns"]==(i+1)*TICK and same_pose(q["odom_xyyaw"],(q["x"],q["y"],q["yaw"])),
                "wrong body time/pose")
        if not i:
            continue
        r=rows[i-1]
        require(q["source_status"]==r and q["source_version"]==r["version"]==i and
                q["source_plan_ns"]==q["nav_ack_ns"]==r["stamp_ns"]==r["plan_ns"]==i*TICK and
                (r["ok"] or not(q["signed_m"] or q["turn_rad"])),"wrong control source at v"+str(i))
        if "measured_pose" in r:
            require(same_pose(r["measured_pose"],track[i-1]["odom_xyyaw"]),"wrong source pose")
    return track


def decode(root,stem,track):
    index=root/(stem+".json")
    archive=index.with_suffix(".zip")
    info=read(index)
    frames,names,prefix=index_frames(info,len(track))
    n=len(track)-1
    gaps=[i for i in range(1,n+1) if set(frames.get(i,{}))!={HT,ODOM}]
    require(not gaps,stem+" missing executed input versions "+str(gaps))
    require(prefix==len(frames) and n<=prefix<=n+1,"noncontiguous tail")
    require(digest(archive)==info["sha256"] and archive.stat().st_size==info["compressed_bytes"],"wrong ZIP")
    seen=set()
    counts=[]
    checked=0
    with ZipFile(archive) as z:
        require(len(z.namelist())==len(names) and set(z.namelist())==names,"ZIP member mismatch")
        for v in range(1,prefix+1):
            ns=v*TICK
            pair=frames[v]
            for topic,item in pair.items():
                require(item["name"]==f"{ns}/{topic.split('/')[-1]}.cdr","member/stamp mismatch")
            check_odom(payload(z,pair[ODOM]),ns,track[v-1])
            x,y=measured(payload(z,pair[HT]),ns)
            seen.update(zip(x.tolist(),y.tolist()))
            counts.append(len(seen))
            if v<=n:
                row=track[v]["source_status"]
                if "measured_cells" not in row and row["status"]=="work_budget":
                    continue
                require(row["measured_cells"]==len(seen) and abs(row["measured_m2"]-len(seen)/625)<1.e-7,
                        "measured support mismatch at v"+str(v))
                checked+=1
    return dict(pairs=prefix,unexecuted_final_pair=prefix==n+1,coverage_receipts_checked=checked,
                index_sha256=digest(index),archive_sha256=info["sha256"],cells_at_last_source=counts[n-1]),frames,counts


def observer(folder,track):
    result,frames,counts=decode(folder,"rejection_cdr",track)
    meta=read(folder/"observations.json")
    leftovers=meta["unpaired"]
    require(not meta["archive_loss"] and not meta["archive_paused"] and
            meta["paired_frames"]==meta["continuous_pairs"]==result["pairs"] and
            (not leftovers or (not result["unexecuted_final_pair"] and
             leftovers=={str(len(track)*TICK):[ODOM]})),"observer loss or unexpected partial tail")
    result["unpaired_readback_odom_only"]=bool(leftovers)
    return result,frames,counts


def audit(folder,consumer):
    """Additional capture gate. Original navigation budget, wire and sweep checks still apply."""
    folder,consumer=Path(folder),Path(consumer)
    track=receipts(folder)
    side,a,x=observer(folder,track)
    joined,b,y=decode(consumer,"consumer_cdr",track)
    verified=instrument("planner_sink.py").verify_consumer(consumer,joined["pairs"])
    info=read(consumer/"consumer_cdr.json")
    require(info["limits"]==dict(capacity=8,max_enqueue_ns=TICK,max_queue_ns=3_000_000_000),
            "different consumer limits")
    require(b.keys()<=a.keys() and y==x[:len(y)],"missing independent observation of a join")
    for v,pair in b.items():
        for topic,entry in pair.items():
            require(all(entry[k]==a[v][topic][k] for k in ("name","sha256","bytes")),
                    "CDR mismatch at v"+str(v))
    return dict(complete=True,executed=len(track)-1,readbacks=len(track),observer=side,planner=joined,
                matched_packets=2*len(b),verified_consumer=verified,timing_warnings=info["timing_warning_versions"],
                trajectory_sha256=digest(folder/"feedback/trajectory.jsonl"))


if __name__=="__main__":
    parser=ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest="cmd",required=True)
    sub.add_parser("inspect")
    sub.add_parser("stage").add_argument("dest",type=Path)
    cmd=sub.add_parser("audit")
    cmd.add_argument("folder",type=Path)
    cmd.add_argument("consumer",type=Path)
    args=parser.parse_args()
    out=audit(args.folder,args.consumer) if args.cmd=="audit" else stage(getattr(args,"dest",None))
    print(json.dumps(out,indent=2,allow_nan=False))
