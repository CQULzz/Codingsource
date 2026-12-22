"""Compare measurement-centre fallback with more of the original queue on frozen HT.

One atom request includes an orientation, a motion command, or a terminal
stop. Audit replays count each step again. The operation count excludes goal
arithmetic and visibility rays, so report elapsed time as well.
"""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
from time import perf_counter_ns
from zipfile import ZipFile

from rclpy.serialization import deserialize_message
from diagnose_prefix import GridMap,Odometry,decode_grid,xytheta,events
from probe_boundary import rebuild
from scanner_contract import archive_calibration
from scout_navigation import lattice as T
from scout_navigation.engine import quantize,ingress
from scout_navigation.motion import measured_sweep
from scout_navigation.observation import propose,eligible
from scout_navigation.probe import probe
from scout_navigation.storage import record_footprint,update_undriven
from scout_navigation.terrain import Layer


class Cap(Exception):
    pass


class Counted(Layer):
    def init(self,cap=None):
        self.cap=cap
        self.calls=0
        self.misses=0
        self.depth=0
        self.cache={}
        return self

    def spend(self):
        if self.cap is not None and self.calls>=self.cap:
            raise Cap
        self.calls+=1

    def check(self,u,c):
        self.spend()
        self.depth+=1
        try:
            return super().check(u,c)
        finally:
            self.depth-=1

    def _check(self,p,c):
        if not self.depth:
            self.spend()
        self.misses+=1
        return super()._check(p,c)


def one(m,target,trajectory,kind,limit=None):
    layer=Counted(m).init(limit)
    m.layer=layer
    chosen=None
    interrupted=False
    cluster={}
    start=perf_counter_ns()
    try:
        if kind=="larger_queue":
            chosen=probe(m,target,cap=12000)
        else:
            chosen=probe(m,target)
            if not chosen and kind=="sensor" and m.layer.ok(target):
                chosen,cluster=propose(m,target,trajectory,set())
    except Cap:
        interrupted=True
    elapsed=(perf_counter_ns()-start)*1.e-6
    return dict(method=kind,requests=layer.calls,fresh=layer.misses,interrupted=interrupted,
                end=chosen and chosen["end"],word=chosen and chosen["word"],cluster=cluster,elapsed_ms=elapsed)


def compare(m,rows,i,repeat):
    r=rows[i-1]
    trail=[tuple(u["measured_pose"][:3]) for u in rows[:i]]
    bridge,why=ingress(m.layer,tuple(r["measured_pose"]))
    assert bridge and not why
    m.root=bridge["root"]
    target=quantize(r["requested_goal"])
    warm=one(m,target,trail,"sensor")
    methods=(("original",None),("sensor",None))
    if warm["cluster"]:
        methods+=(("larger_queue",warm["requests"]),)
    results=[]
    for j in range(repeat):
        k=j%len(methods)
        for name,limit in methods[k:]+methods[:k]:
            results.append(one(m,target,trail,name,limit))
    groups={}
    for key,limit in methods:
        trials=[q for q in results if q["method"]==key]
        summary={k:v for k,v in trials[0].items() if k!="elapsed_ms"}
        assert all({k:v for k,v in q.items() if k!="elapsed_ms"}==summary for q in trials)
        summary.update(median_ms=median(q["elapsed_ms"] for q in trials),times=[q["elapsed_ms"] for q in trials])
        groups[key]=summary
    if warm["cluster"]:
        # Additional high-budget control retaining the original body-coverage filter.
        groups["large_uncapped_work"]=one(m,target,trail,"larger_queue")
        if warm["end"]:
            # A chosen centre must be suppressed regardless of arrival heading.
            repeated,_=propose(m,target,trail,{warm["end"][:2]})
            assert not repeated or repeated["end"][:2]!=warm["end"][:2]
            # A measured stop at that base position may not create a spin bonus.
            p=warm["end"]
            trial_trail=trail[:-1]+[(p[0]*T.S,p[1]*T.S,T.TH[(p[2]+8)%16])]+trail[-1:]
            assert all(port[:2]!=p[:2] for _,port,*_ in eligible(m,target,trial_trail,set())[0])
    return dict(version=i,measured=trail[-1],methods=groups)


def run(folder,first,last,repeat):
    archive_calibration(folder)
    rows=events(folder)
    m,p,row,digest=rebuild(folder,first)
    visited={}
    previous=None
    for r in rows[:first]:
        pose=tuple(r["measured_pose"][:3])
        record_footprint(visited,measured_sweep(previous,pose))
        previous=pose
    manifest=json.loads((folder/"rejection_cdr.json").read_text())
    print(json.dumps(dict(archive=digest,scope="per-map CPU replay, new layer caches, fixed template warmup",
                          operation="atom requests including memo hits and audited replays")),flush=True)
    with ZipFile(folder/"rejection_cdr.zip") as z:
        for i in range(first,last+1):
            r=rows[i-1]
            if i>first:
                pair={}
                for name,cls in (("odom",Odometry),("ht",GridMap)):
                    ref=manifest["frames"][str(i*100000000)]["/scout/"+name]
                    buf=z.read(ref["name"])
                    assert sha256(buf).hexdigest()==ref["sha256"]
                    pair[name]=deserialize_message(buf,cls)
                p=decode_grid(pair["ht"])
                pose=xytheta(pair["odom"].pose.pose)
                assert int(p["ns"])==r["stamp_ns"]==i*100000000
                m.ingest_ht(p,task=m.task,parent=m.version,root=(*quantize(pose),r["measured_pose"][3]))
                record_footprint(visited,measured_sweep(previous,pose))
                previous=pose
            assert update_undriven(m.tiles,visited)==r["untraversed_cells"]
            out=compare(m,rows,i,repeat)
            print(json.dumps(out,allow_nan=False),flush=True)


if __name__=="__main__":
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--begin",type=int,required=True)
    parser.add_argument("--stop",type=int,required=True)
    parser.add_argument("--repeat",type=int,default=5)
    a=parser.parse_args()
    run(a.folder,a.begin,a.stop,a.repeat)
