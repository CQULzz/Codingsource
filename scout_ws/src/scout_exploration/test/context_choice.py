"""Conditional selection test. Predictions use a single admitted map and verified words.

No controller, ROS context, network inference or terrain modification. Reconstruct
the Indoor door and exploration snapshots in separate processes because they
were recorded with different navigation snapshots.
"""
from argparse import ArgumentParser
from fractions import Fraction
from functools import lru_cache
import json
from pathlib import Path
import sys
from zipfile import ZipFile
import numpy as np
from scipy.ndimage import minimum_filter

WS=Path(__file__).resolve().parents[3]
EVIDENCE=WS/"evidence/exploration/path_ticks_receipts"
SIM=WS/"evidence/sim"
INF=32767
MODES=("first","optimistic")
DX,DY=np.mgrid[-6:7,-6:7]
DISK=(DX**2+DY**2)*.04**2<=.25**2


def require(ok,why):
    if not ok:
        raise ValueError(why)


def package(mode):
    root=(SIM/"door_followup/frozen" if mode=="door" else WS/"evidence/exploration/path_ticks_study/build_frozen")
    for pkg in ("scout_navigation","scout_exploration"):
        sys.path.insert(0,str(root/"src"/pkg))
    import scout_navigation, scout_exploration
    for pkg in (scout_navigation,scout_exploration):
        require(Path(pkg.__file__).resolve().is_relative_to(root),"mixed historical modules")
    return root


@lru_cache(1)
def fan():
    from scout_navigation.explore import _rays
    rays=_rays(60,96)
    n=max(map(len,rays))
    return np.array([[[g[0],g[-1]] for g in (*r,*([r[-1]]*(n-len(r))))] for r in rays],dtype=np.int32)


def candidates(m,root,offers):
    """Require a checked outward path, full stop and inverse from the resulting gear."""
    from scout_navigation import lattice as T
    from scout_exploration.path_value import samples
    out=[]
    for i,r in enumerate(offers):
        word=r["word"]
        end,n,positions=samples(root,word)
        f=m.layer.replay(root,word,audit=True)
        require(f["ok"] and f["end"]==end==tuple(r["end"]),"invalid offered path")
        b=m.layer.replay(end,T.invert(word),audit=True)
        origin=r["origin"]
        reason=("no_translation" if not positions else "tick_budget" if n>150 else
                "reverse_denied" if not b["ok"] else "wrong_return" if b["end"][:3]!=root[:3] else None)
        out.append(dict(index=i,origin=origin,end=end,word=word,reverse_word=T.invert(word),ticks=n,
                        margin=f["margin"],return_check=b,excluded=reason))
    return out


def timed(root,word):
    """Exact translated controller sample positions, plus pivots and one arrival ACK."""
    from scout_navigation import lattice as T
    from scout_exploration.path_value import samples
    from receipt_audit import controls
    u=root
    points=[]
    for c in word:
        v=T.next_state(u,c)
        steps=controls(u,c)[1][:-1]
        ds=T.signed(u[2],c)[0]
        for k in range(1,len(steps)+1):
            alpha=min(1.,k*.06/abs(ds)) if ds else 0.
            points.append(tuple(round(a+alpha*(b-a)) for a,b in zip(u[:2],v[:2])))
        u=v
    points.append(u[:2])
    end,n,pts=samples(root,word)
    require(end==u and n==len(points) and set(points)-{root[:2]}==pts-{root[:2]},"different tick geometry")
    return points


def eligible(g):
    """Keep reasons distinct. Require a pure spatial deficit at already measured readers."""
    reasons=set()
    s=g["support"]
    if s["hard"]: reasons.add("hard")
    if s["veto"]>s["hard"]: reasons.add("quality_veto")
    if s["unsupported"]>s["veto"]: reasons.add("missing_support")
    if s["expired"]: reasons.add("expired_support")
    if g.get("reversible_prefix") is False: reasons.add("return_denied")
    if g["reason"]=="ok": reasons.add("already_allowed")
    missing=[]
    for r in g["readers"]:
        w=r["wire"]
        if r["hard_history"]: reasons.add("hard")
        elif r["veto"]: reasons.add("quality_veto")
        if r["latest_low"]: reasons.add("current_low")
        if r["latched_below_gate"]: reasons.add("latched_low")
        if r["layer_gate"] in ("direction_veto","unpaid_score"): reasons.add(r["layer_gate"])
        if r["context"]!="interior": reasons.add(r["context"])
        if r["expired_in_window"]: reasons.add("expired_context")
        if not w["in_crop"]: continue
        if not w["me"]: reasons.add("unmeasured_reader")
        if not r["direct"]: reasons.add("no_current_direct")
        if w["score"] is None:
            missing.append(tuple(r["gate"]))
            if w["me"] and r["deficit"]==0 and not r["expired_in_window"]: reasons.add("unexplained")
        elif r["layer_gate"]!="ok": reasons.add("known_gate_denial")
    if not missing and not any(x in reasons for x in ("outside_crop","halo_unknown")):
        reasons.add("no_missing_direction")
    return sorted(reasons),missing


def footprints(p,near,active):
    """A possible source can cover many cells. The same far cell is counted once."""
    fields={}
    a,b=(120+round(x/.04) for x in p["xy"][:2])
    for target in active:
        for r in target["readers"]:
            if r["wire"]["score"] is not None: continue
            key=tuple(r["gate"][:2])
            i,j=a-key[0],b-key[1]
            require(31<=i<=209 and 31<=j<=209,"incomplete halo")
            rows,cols=np.nonzero(~near[i-25:i+26,j-25:j+26])
            require(len(rows)==r["far"]>260 and p["me"][i,j],"unbound far support")
            fields[key]=(rows+i-25,cols+j-25,len(rows)-260)
    return fields


def exposures(m,p,positions,readers):
    """Reuse the frozen first-unseen gain. A separate upper scenario looks beyond unknowns.

    The broad model is a falsification aid only. A ray cannot certify a source.
    Both models stop at veto. Neither writes a cell to Mission or modifies the HT.
    """
    from scout_exploration.path_value import views
    from scout_navigation.storage import SIZE
    gains=views(m,positions)
    source=p["me"] | (p["ob"] & np.isfinite(p["h"]))
    a,b=(120+round(x/.04) for x in p["xy"][:2])
    lower=np.min(list(positions),axis=0)-63
    upper=np.max(list(positions),axis=0)+64
    flags=np.zeros(tuple(upper-lower),np.uint8)
    for (tx,ty),tile in m.tiles.items():
        origin=np.array((tx*SIZE,ty*SIZE))
        start=np.maximum(lower,origin)
        stop=np.minimum(upper,origin+SIZE)
        if (start>=stop).any(): continue
        def cut(offset):
            return tuple(slice(int(i),int(j)) for i,j in zip(start-offset,stop-offset))
        q=flags[cut(lower)]
        for name,value in (("direct",1),("veto",2)):
            q[tile[name].T[cut(origin)]]=value
    for x,y in readers:
        if np.all(lower<=(x,y)) and np.all(upper>(x,y)):
            place=tuple(np.array((x,y))-lower)
            require(flags[place]==1,"required reader is not direct")
            flags[place]=3
    out={}
    for xy in sorted(positions):
        coord=fan()+np.asarray(xy,dtype=np.int32)
        z=flags[coord[...,0]-lower[0],coord[...,1]-lower[1]]
        legal=~np.logical_or.accumulate((z==2).any(2),axis=1)
        visible=~np.logical_or.accumulate(((z==0)|(z==2)).any(2),axis=1)
        hit={tuple(row) for row in coord[(z==3)&visible[...,None]].tolist()}
        i,j=coord[legal].reshape(-1,2).T
        i,j=a-i,b-j
        ok=(0<=i)&(i<241)&(0<=j)&(j<241)
        i,j=i[ok],j[ok]
        broad=np.unique((241*i+j)[~source[i,j]])
        first=np.array([241*(a-x)+(b-y) for x,y in gains[xy] if 0<=a-x<241 and 0<=b-y<241
                        and not source[a-x,b-y]],dtype=np.int32)
        require(np.isin(first,broad).all(),"first source outside optimistic fan")
        out[xy]=(first,broad,hit)
    return out,gains


def opportunities(positions,table,fields,groups):
    """Earliest tick whose cumulative distinct potential source sites could fill every deficit."""
    stamps=np.full((2,241*241),INF,np.int16)
    center={}
    visited=set()
    for tick,xy in enumerate(positions,1):
        if xy in visited: continue
        visited.add(xy)
        a,b,hit=table[xy]
        for k,idx in enumerate((a,b)):
            stamps[k,idx]=np.minimum(stamps[k,idx],tick)
        for key in hit:
            center.setdefault(key,tick)
    def evaluate(mode,stamp):
        earliest=minimum_filter(stamp.reshape(241,241),footprint=DISK,mode="constant",cval=INF)
        times={}
        details=[]
        for key,(x,y,d) in sorted(fields.items()):
            value=earliest[x,y]
            t=int(np.partition(value,d-1)[d-1])
            times[key]=t
            details.append(dict(center=key,required=d,possible_far_cells=int((value<INF).sum()),
                                earliest_tick=None if t==INF else t))
        return dict(readers=details,groups=complete(times))
    def complete(times):
        vals=[max(times.get(x,INF) for x in keys) for keys in groups]
        return [None if x==INF else int(x) for x in vals]
    return dict(center=dict(groups=complete(center)),**{mode:evaluate(mode,stamps[k]) for k,mode in enumerate(MODES)})


def forecast(m,p,groups,offers):
    """Pure decision boundary. Accept only known checked candidates and current evidence."""
    from probe_context import context
    from scout_exploration.path_value import evidence_digest, union
    evidence=evidence_digest(m)
    root=m.root
    out=candidates(m,root,offers)
    active=[]
    blocked=[]
    for g in groups:
        failures,missing=eligible(g)
        if failures:
            blocked.append(dict(at=g["at"],cmd=g["cmd"],reason=g["reason"],exclusion=failures))
        else:
            require(missing and g["reason"]=="no_score","not a spatial denial")
            active.append(g)
    fields=footprints(p,context(p)[1],active)
    keys=[tuple(sorted({tuple(r["gate"][:2]) for r in g["readers"] if r["wire"]["score"] is None}))
          for g in active]
    unique=list(dict.fromkeys(keys))
    positions={r["index"]:timed(root,r["word"]) for r in out if not r["excluded"]}
    table,gain=exposures(m,p,{root[:2]}.union(*map(set,positions.values())),fields)
    here=opportunities([root[:2]],table,fields,unique)
    for r in out:
        if r["excluded"]: continue
        path=positions[r["index"]]
        r["proxy"]=len(union(gain,set(path)-{root[:2]}))
        r["forecast"]=opportunities(path,table,fields,unique)
        r["novel"]={mode:[i for i,(a,b) in enumerate(zip(here[mode]["groups"],data["groups"]))
                           if a is None and b is not None] for mode,data in r["forecast"].items()}
        require(all(a is None or (b is not None and b<=a) for a,b in zip(
            r["forecast"]["first"]["groups"],r["forecast"]["optimistic"]["groups"])),"fan not monotone")
    def rank(available):
        if not available: return None
        def rate(r):
            return (-Fraction(r["proxy"],r["ticks"]),r["ticks"],-r["margin"],r["end"],r["index"])
        best=min(available,key=rate)
        result={"ordinary":best["index"]}
        for mode in ("center",*MODES):
            winner=min(available,key=lambda r:(-Fraction(len(r["novel"][mode]),r["ticks"]),rate(r)))
            result[mode]=winner["index"]
        return result
    allowed=[r for r in out if not r["excluded"]]
    require(evidence_digest(m)==evidence,"forecast changed mission")
    return dict(version=m.version,root=root,evidence=evidence,groups=active,denials_excluded=blocked,
                unique_missing_xy_groups=unique,group_to_pack=[unique.index(k) for k in keys],stay=here,
                candidates=out,ranking=rank(allowed),
                original_only=rank([r for r in allowed if r["origin"]=="original"]))


def door():
    from context_candidates import RUN,DETOUR,T,Mission,quantize,packet,digest,group,context,load,lines
    proof=load(EVIDENCE/"context_candidates.json")
    index=load(RUN/"rejection_cdr.json")
    track=lines(RUN/"trajectory.jsonl")
    require(index["sha256"]==proof["hashes"][RUN.name]["rejection_cdr.zip"]==digest(RUN/"rejection_cdr.zip"),
            "different probe archive")
    m=None
    with ZipFile(RUN/"rejection_cdr.zip") as z:
        for v in range(1,720):
            p=packet(z,index,v,track)
            nav=track[v]["source_status"]
            pose=nav["measured_pose"]
            root=(*quantize(pose[:3]),pose[3])
            if m is None:
                m=Mission("frozen",root,sim_prior=True,start_xy=(0.,0.))
            m.ingest_ht(p,task=m.task,parent=m.version,root=root)
            require((len(m.direct),len(m.veto),len(m.scores),len(m.measured_seen))==
                    (nav["direct"],nav["veto"],nav["scored"],nav["measured_cells"]),"different held map")
    batch=proof["batches"][0]
    require(m.version==batch["version"]==719 and proof["shared_input_through"]>=719,"not a common start")
    a,b,probe,detour=batch["arms"]
    require(a["word"]==probe["word"] and probe["source"]==RUN.name and detour["source"]==DETOUR.name and
            all(not r["ingress"] and tuple(r["root"])==root for r in (a,b,probe,detour)),"different ingress")
    # Whitelist only the words/costs and current gate geometry. No subsequent label enters forecast.
    offers=[dict(word=r["word"],end=r["end"],origin=tag) for r,tag in
            ((a,"online_probe"),(detour,"online_detour"),(b,"offline_over_search_budget"))]
    image=context(p)[2:]
    targets=[group(m,p,image,tuple(r["end"]),r["missing_command"]) for r in (a,b)]
    # B is a negative eligibility control, never available in the online comparison.
    live=forecast(m,p,targets[:1],offers[:2])
    expanded=forecast(m,p,targets,offers)
    require(live["groups"] and len(expanded["groups"])==2 and not b["within_original_160"],"wrong door selection")
    expanded["ineligible_under_original"]=[dict(candidate=2,already_swept=not b["undriven"],
        first_pop=b["first_greedy_pop"],original_limit=160)]
    return dict(scope="Two individually authorized legs under different policies with identical admitted observations. "
                "The third, previously swept endpoint is offline-only. No single online joint nomination.",
                original=live,off_budget_diagnostic=expanded)


def link_door(result):
    from context_candidates import RUN,DETOUR,load
    proof=load(EVIDENCE/"context_candidates.json")
    labels={}
    for idx,run in enumerate((RUN,DETOUR)):
        assigned=proof["batches"][0]["arms"][2+idx]["execution"]
        obs=proof["labels_by_observed_run"][run.name]
        stop=assigned["assigned_until_exclusive"]
        ticks=len(assigned["owned_ticks"])
        which=result["original"]["candidates"][idx]
        require(stop==719+ticks,"inconsistent observed horizon")
        valid=[x for x in obs["series"] if x["arm"]==0 and 719<x["version"]<=stop]
        end=assigned["endpoint_entities"]
        arrival=next((v for v in end if v<=stop),None)
        labels[run.name]=dict(candidate=idx,owned_ticks=ticks,first_destination_reached=arrival,
            last_eligible_observation=stop,first_joint_score_on_owned=next(
            (r["version"] for r in valid if r["all_scored"]),None),
            first_pass_inside_owned=next((r["version"] for r in valid if r["atom"]=="ok"),None),
            first_joint_roundtrip_inside_owned=next(
            (r["version"] for r in valid if r["atom_and_original_roundtrip"]),None),
            last_owned_observation=valid[-1] if valid else None,
            predicted_exposure_reached={name:(None if t is None else t<=ticks)
                for name in ("center",*MODES) for t in which["forecast"][name]["groups"]},
            full_archive_diagnostic_only=obs["summary"][0])
    result["observed_on_own_branch"]=labels


def exploration(folder):
    from gap_audit import observations, paired, read_nav, Engine, inspect, _branch, POLICIES, near, complete_lines
    from context_candidates import group,context
    from scout_navigation import lattice as T
    from probe_receipts import sample
    from scout_exploration.path_value import evidence_digest
    from receipt_audit import controls
    from math import dist
    compact=folder.name=="frozen87"
    history=json.loads((EVIDENCE/("gap_"+folder.name+".json")).read_bytes())
    archive={r["version"]:r for r in history["decisions"]}
    stream=paired(folder) if compact else observations(folder/"observations")
    e=Engine(mode="exploration",sim_prior=True,policy="pair")
    status=iter(read_nav(folder))
    track=iter(complete_lines(folder/"trajectory.jsonl"))
    output=[]
    owner=None
    for v,(p,pose,gear) in enumerate(stream,1):
        q=next(track)
        require(q["stamp_ns"]==p["ns"]==v*100000000 and near(q["odom_xyyaw"],pose),"bad input")
        if q["state"]=="reached":
            require(near(pose,e.target) and e.feedback("reached"),"unbound arrival")
        e.ingest(p,pose,gear)
        m=e.mission
        if owner is not None:
            result,commands=owner
            z=result["observed"]
            j=v-result["version"]-1
            require(dist(commands[j],(q["signed_m"],q["turn_rad"]))<1e-7 and
                    q["source_version"]==v-1 and p["ns"]-100000000==q["nav_ack_ns"]==q["source_plan_ns"],
                    "historical control change before label")
            z["owned_inputs"]+=1
            z["last_observation"]=v
            for n,g in enumerate(result["groups"]):
                metrics=z["gate_groups"][n]
                keys=[tuple(r["gate"]) for r in g["readers"]]
                fields=[sample(p,key[:3]) for key in keys]
                measured=all(f.get("me") for f in fields)
                fresh=all(f.get("fresh") for f in fields if f.get("in_crop")) and measured
                scored=all(f.get("score") is not None for f in fields)
                allowed=all(m.layer.gates([key])[0]=="ok" for key in keys)
                atom=m.layer._check(tuple(g["at"][:3]),g["cmd"])[0]=="ok"
                route=g["prefix"]
                start=tuple(result["root"])
                out=m.layer.replay(start,route,audit=True)
                back=m.layer.replay(tuple(g["at"]),T.invert(route),audit=True)
                reversible=out["ok"] and back["ok"] and out["end"]==tuple(g["at"]) and back["end"][:3]==start[:3]
                for key,hit in (("all_fresh",fresh),("all_scored",scored),("gates_pass",allowed),
                                ("atom_allowed",atom),("atom_and_original_roundtrip",atom and reversible)):
                    if hit and metrics[key] is None: metrics[key]=v
                if v==result["version"]+1 or q["state"]=="reached":
                    metrics["measurements"].append(dict(version=v,readers=fields,atom_allowed=atom,
                                                       gates_pass=allowed,original_roundtrip=reversible))
            if q["state"]=="reached":
                require(j+1==len(commands),"early arrival")
                z["arrival"]=v
                owner=None
        if v>1 and q["state"]=="reached":
            require(not e.bridge["word"] and not e.path,"only on-grid historical prefixes")
            row=inspect(_branch(e,POLICIES[0]))
            require(row["evidence"]==evidence_digest(m)==archive[v]["evidence"] and
                    row["menu"]==archive[v]["menu"],"different snapshot or first menu")
            groups=[]
            image=context(p)[2:]
            for item in row["distinct_atoms"]:
                x,y,h,c=item["atom"]
                prefix=item["checked_prefix"]
                if not prefix: continue
                path=m.layer.replay(m.root,prefix["word"],audit=True)
                require(path["ok"] and path["end"][:3]==(x,y,h),"wrong rejected action prefix")
                g=group(m,p,image,path["end"],c)
                g["prefix"]=prefix["word"]
                g["reversible_prefix"]=prefix["return_ok"]
                groups.append(g)
            result=forecast(m,p,groups,row["offers"])
            result["search_budget_failures"]=row["first_search_status"]
            result["menu_sha256"]=row["menu"]
            for r in result["candidates"]:
                if not r["excluded"]:
                    require(r["proxy"]==row["offers"][r["index"]]["proxy"],"ordinary gain mismatch")
            output.append(result)
        x=json.loads(json.dumps(e.plan(),allow_nan=False))
        ref=next(status)
        require(all(x[k]==ref[k] for k in ("grid_root","word","target","status","measured_cells","scored",
                                           "veto","decision_version")),f"archived path mismatch at v{v}")
        if v>1 and q["state"]=="reached":
            idx=next((r["index"] for r in result["candidates"] if x["word"]==r["word"]),None)
            # Only an identical, actually dispatched leg owns the following observations.
            result["observed"]=dict(index=idx,word=x["word"],owned_inputs=0,last_observation=None,
                arrival=None,gate_groups=[dict(all_fresh=None,all_scored=None,gates_pass=None,atom_allowed=None,
                atom_and_original_roundtrip=None,measurements=[]) for g in result["groups"]])
            if idx is not None:
                owner=(result,controls(m.root,x["word"])[1])
    require(v==history["observations"] and [r["version"] for r in output]==list(archive),"unexpected history")
    return dict(scope="Original pair receipts only. No label applied to a different first leg.",
                folder=folder.name,measured_observations=v,decisions=output)


if __name__=="__main__":
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("mode",choices=["door","indoor","tunnel"])
    mode=parser.parse_args().mode
    root=package(mode)
    if mode=="door":
        result=door()
        link_door(result)
    else:
        result=exploration(SIM/("pair87_capture/frozen87" if mode=="indoor" else "tunnel_explorewirecmu01"))
    print(json.dumps(dict(source=str(root.relative_to(WS)),**result),allow_nan=False,indent=2))
