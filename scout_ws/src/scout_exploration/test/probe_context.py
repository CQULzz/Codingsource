"""Reconstruct HT context validity, not network inference, from the recorded flat Indoor run.

Source Humble and the Scout messages overlay, then run from scout_ws:
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python3 -B src/scout_exploration/test/probe_context.py
"""
from collections import Counter
import json
from math import remainder, tau
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.ndimage import distance_transform_edt

from probe_receipts import ROOT, RUN, T, digest, load, match, packet, readbacks, require, same, template, world
from scout_navigation.motion import centre
from scout_navigation.prior import inside

CUDA = Path("/mnt/data/lzz/Scout_project/home/lzz/HT_Explo_review/tools/ht_cupy_bridge/cuda_ht_context.py")
PIN = "549f70710bb389144d1acb9cc0268dd81fd482d6232bb892195941dc76140f1d"
RADIUS, HALF, REACH = .25, 25, 6
DEPTH = HALF+REACH
LIMIT = 260  # 51² sites, >= 90% near. Not fitted to any receipt.
CORE = np.s_[DEPTH:-DEPTH,DEPTH:-DEPTH]
W = np.s_[REACH:-REACH,REACH:-REACH]
BINS = ("1","2-4","5-8","9-16","17-32",">32","expiry_only","expiry_and_deficit")
COUNTS = ("missing","scored","lost","fresh","fresh_scored","fresh_lost","next_no_expiry",
          "next_no_expiry_lost","scored_all_old_expired_now_fresh","scored_any_old_expired_now_me_not_fresh",
          "scored_any_old_expired_now_ob","scored_any_old_expired_now_no_source",
          "scored_far_unchanged","scored_far_decreased","scored_far_increased","scored_far_unknown")


def bind():
    refs = load(RUN/"sources.json")
    hashes = {}
    for pkg,names in (("scout_perception",("upstream","gpu","messages")),
                      ("scout_navigation",("messages","motion","lattice","prior"))):
        for name in names:
            path = f"src/{pkg}/{pkg}/{name}.py"
            hashes[path]=digest(ROOT/path)
            require(hashes[path]==refs[path], "source changed: "+path)
    require(digest(CUDA)==PIN and PIN in (ROOT/"src/scout_perception/scout_perception/upstream.py").read_text(),
            "CUDA source changed")
    hashes[str(CUDA)]=PIN
    cmd=load(RUN/"cmd.json")
    require("terrain_profile:=flat" in cmd and "variance_profile:=cmu" in cmd,"wrong profile")
    index=load(RUN/"rejection_cdr.json")
    history=load(RUN/"history.json")
    for name in ("trajectory.jsonl","receipts.jsonl","rejection_cdr.zip","rejection_cdr.json"):
        hashes[name]=digest(RUN/name)
        require(hashes[name]==history["sha256"][name],"changed capture "+name)
    require(hashes["rejection_cdr.zip"]==index["sha256"],"unbound capture")
    return index,hashes


def context(p):
    """Integer area counts inside the wire crop. Never extrapolate its unpublished rim."""
    finite=np.isfinite(p["h"])
    source=p["me"] | (p["ob"] & finite)
    require(source.any() and np.array_equal(finite & ~source,p["expired"]) and
            np.array_equal(p["ph"],p["me"]) and not (p["ob"]&p["me"]).any(),"bad source mask")
    approved=p["v"] & p["ph"] & ~p["ob"]
    require(np.array_equal(np.isfinite(p["s"]),np.broadcast_to(approved,p["s"].shape)),
            "wire channel mask mismatch")
    near=distance_transform_edt(~source)*T.S<=RADIUS
    def box(a):
        t=np.pad(a,((1,0),(1,0))).cumsum(0,dtype=np.int32).cumsum(1,dtype=np.int32)
        return (t[51:,51:]-t[51:,:-51]-t[:-51,51:]+t[:-51,:-51])[W]
    far,expired=box(~near),box(p["expired"])
    require(np.array_equal((far<=LIMIT)&(expired==0),p["v"][CORE]),"wire v mismatch")
    return source,near,far,expired


def transition(previous,current,version,origin):
    """Attribute changed near flags to actual newly present source coordinates, in world cells."""
    old_src,old_near=previous[:2]
    src,near,me,fresh,ob=current
    plus=np.argwhere(src & ~old_src)
    minus=np.argwhere(~src & old_src)
    gained=np.argwhere(near[W] & ~old_near[W])+REACH
    lost=np.argwhere(~near[W] & old_near[W])+REACH
    key=lambda ij:(np.asarray(origin[:2])+DEPTH-ij).tolist()
    witnesses=[]
    for i,j in plus:
        helped=[key(q) for q in gained if ((q-[i,j])**2).sum()*T.S**2<=RADIUS**2]
        witnesses.append(dict(xy=key([i,j]),me=bool(me[i,j]),ob=bool(ob[i,j]),fresh=bool(fresh[i,j]),
                              covered=helped))
    require({tuple(p) for witness in witnesses for p in witness["covered"]}=={tuple(key(q)) for q in gained},
            "unattributed near change")
    return dict(version=version,added=witnesses,removed=[key(q) for q in minus],
                gained_near=[key(q) for q in gained],lost_near=[key(q) for q in lost])


def actual_atoms(track):
    """Retrospective labels only. Match an entire lattice primitive, including partial tail ticks."""
    v=1
    while v<len(track):
        x=track[v]["source_status"]
        a,b,r=track[v-1]["odom_xyyaw"]
        h=min(range(16),key=lambda n:abs(remainder(T.TH[n]-r,tau)))
        u=(round(a/T.S),round(b/T.S),h,x["measured_pose"][3])
        c=x["word"][:1]
        if c and same(world(u),(a,b,r)):
            test=match(track,v,u,c)
            end=test["end_entity"]
            if test["complete"] and all(track[t]["source_status"]["word"].startswith(c) for t in range(v,end)):
                gates=[(u[0]+dx,u[1]+dy,k,z) for dx,dy,k,z in template(h,c)[1]]
                yield dict(source=v,end_entity=end,atom=(*u[:3],c),gates=gates)
                v=end
                continue
        v+=1


def recovered(atoms,gates,fields,start):
    """Join past missing context to later executed atoms without labelling a prior rejection."""
    by_gate={key:i for i,key in enumerate(gates)}
    families=Counter()
    all_exposures=Counter()
    versions=set()
    rows=[]
    late=[]
    first_events=set()
    first_counts=Counter()
    for action in atoms:
        n=action["source"]
        witnessed=[]
        for g in action["gates"]:
            col=by_gate[g]
            present=fields["me"][:,col]
            valid=fields["v"][:,col]
            score=fields["score"][:,col]
            gap=np.flatnonzero((present & ~valid)[:n])
            prior=inside((0.,0.),g[:2]) and inside((0.,0.),centre(g))
            all_exposures["gate_visits"]+=1
            if not np.isfinite(score[n]):
                require(prior, "unscored execution outside prior")
                all_exposures["unscored_prior_visits"]+=1
                continue
            require(score[n]>=g[3]/100,"below-threshold executed atom")
            if not len(gap):
                continue
            first=int(gap[0])
            last=int(gap[-1])
            issue=float(score[n])
            changes=np.flatnonzero(np.isfinite(score[last+1:n+1]))
            clear=last+1+int(changes[0])
            require(clear<=n and not valid[last],"bad gap label")
            versions.add(n)
            known=int(fields["far"][last,col])>=0
            def state(j):
                a=fields["far"][j,col]
                return dict(frame=j,me=bool(present[j]),v=bool(valid[j]),fresh=bool(fields["fresh"][j,col]),
                            far=int(a) if a>=0 else None,
                            expired=int(fields["expired"][j,col]) if a>=0 else None,
                            score=float(score[j]) if np.isfinite(score[j]) else None)
            if g not in first_events:
                first_events.add(g)
                first_counts["first_gap_next_scored" if np.isfinite(score[first+1]) else
                             "first_gap_next_unscored"]+=1
            if last>=start:
                late.append((g,n,bool(fields["fresh"][clear,col]),known and fields["far"][clear,col]>=0))
            witnessed.append(dict(gate=g,prior_eligible=prior,first_gap=first,
                                  first_gap_next_scored=bool(np.isfinite(score[first+1])),
                                  last_gap=state(last),next=state(last+1),first_score_after_last_gap=state(clear),
                                  execution_score=issue))
            families["last_gap_reconstructible" if known else "last_gap_halo_unknown"]+=1
            families["fresh_at_recovery" if fields["fresh"][clear,col] else "not_fresh_at_recovery"]+=1
            families["prior_eligible" if prior else "outside_prior_exemption"]+=1
        if witnessed:
            rows.append(dict(source=n,end_entity=action["end_entity"],atom=action["atom"],witnesses=witnessed))
    return dict(complete_atoms=len(atoms),ticks_in_complete_atoms=sum(x["end_entity"]-x["source"] for x in atoms),
                unique_gates=len(gates),**all_exposures,matched_atoms=len(versions),
                matched_visits=sum(len(x["witnesses"]) for x in rows),
                unique_matched_gates=len({r["gate"] for x in rows for r in x["witnesses"]}),
                matched_visits_by_label=dict(families),first_gap_labels_by_unique_gate=dict(first_counts),
                last_gap_since_probe=dict(complete_atoms=len({n for _,n,_,_ in late}),
                    gate_visits=len(late),unique_gates=len({g for g,_,_,_ in late}),
                    unique_xy=len({g[:2] for g,_,_,_ in late}),
                    unique_gates_fresh_at_recovery=len({g for g,_,f,_ in late if f}),
                    visits_with_full_context_both_sides=sum(int(b) for _,_,_,b in late)),
                rows=rows)


def prospective(p,a,b,far,expired):
    """Keep all current measured-unscored interior XYs, without looking at motion or labels."""
    i,j=np.nonzero(p["me"][CORE] & ~p["v"][CORE])
    x,y=i+DEPTH,j+DEPTH
    require(np.all((far[i,j]>LIMIT)|(expired[i,j]>0)),"missing reason for a gap")
    gap=far[i,j]-LIMIT
    any_expired=expired[i,j]>0
    bucket=np.where(any_expired,6+(gap>0).astype(int),np.searchsorted([1,4,8,16,32],gap))
    return a-x,b-y,p["fresh"][x,y],any_expired,gap,bucket,p["expired"],a,b


def join(current,p,a,b,next_far):
    """Only now look up the next published map, including failures and lost measurement."""
    wx,wy,fresh,expired,deficit,bucket,old_mask,old_a,old_b=current
    x,y=a-wx,b-wy
    require(np.all((HALF<=x)&(x<=240-HALF)&(HALF<=y)&(y<=240-HALF)),"incomplete next expiry window")
    measured=p["me"][x,y]
    scored=measured & p["v"][x,y] & ~p["ob"][x,y]
    require(np.array_equal(scored,np.isfinite(p["s"][0,x,y])),"wrong next label")
    row=[len(wx),int(scored.sum()),int((~measured).sum()),int(fresh.sum()),int((fresh&scored).sum()),
            int(expired.sum()),int((expired&scored).sum()),int((p["fresh"][x,y]&scored).sum()),
            int(((deficit>0)&expired).sum())]
    def windows(mask):
        t=np.pad(mask,((1,0),(1,0))).cumsum(0,dtype=np.int32).cumsum(1,dtype=np.int32)
        lo,le=x-HALF,y-HALF
        hi,ri=x+HALF+1,y+HALF+1
        return t[hi,ri]-t[lo,ri]-t[hi,le]+t[lo,le]
    clear=windows(p["expired"])==0
    require(not (scored & ~clear).any(),"a score with unresolved expiry")
    # Match old expired locations in the SAME world window, including when the map origin shifts.
    old=np.zeros_like(old_mask)
    i,j=np.nonzero(old_mask)
    i,j=i+(a-old_a),j+(b-old_b)
    keep=(0<=i)&(i<=240)&(0<=j)&(j<=240)
    old[i[keep],j[keep]]=True
    require(np.array_equal(windows(old)>0,expired),"misaligned previous expiry map")
    restored=expired & scored
    all_new=restored & (windows(old & ~p["fresh"])==0)
    seen=restored & (windows(old & p["me"] & ~p["fresh"])>0)
    veto=restored & (windows(old & p["ob"])>0)
    absent=restored & (windows(old & ~p["me"] & ~p["ob"])>0)
    require(np.array_equal(restored,all_new|seen|veto|absent),"unexplained expiry change")
    core=(x>=DEPTH)&(x<=240-DEPTH)&(y>=DEPTH)&(y<=240-DEPTH)
    change=np.zeros_like(deficit)
    change[core]=next_far[x[core]-DEPTH,y[core]-DEPTH]-LIMIT-deficit[core]
    counts=np.stack([np.bincount(bucket[m],minlength=len(BINS)) for m in (
        np.ones_like(scored),scored,~measured,fresh,fresh&scored,fresh&~measured,clear,clear&~measured,
        all_new,seen,veto,absent,scored&core&(change==0),scored&core&(change<0),scored&core&(change>0),
        scored&~core)],axis=1)
    require(counts.shape==(len(BINS),len(COUNTS)) and np.array_equal(counts[:,1],counts[:,-4:].sum(1)),
            "bad stratification")
    # Exact tied levels for a no-fit ranking. A smaller deficit and fresh=true are ranked first.
    hist=np.stack([np.bincount(deficit[m],minlength=2602) for m in (~expired,~expired&scored)],axis=1)
    # Shared 51x51 windows can turn one changed context site into many scored centers.
    events=[]
    if restored.any():
        cx,cy=x[restored],y[restored]
        covered=np.zeros(len(cx),dtype=bool)
        for i,j in np.argwhere(old):
            touched=(np.abs(cx-i)<=HALF)&(np.abs(cy-j)<=HALF)
            if not touched.any():
                continue
            covered|=touched
            events.append(dict(xy=[int(a-i),int(b-j)],restored_centers=int(touched.sum()),
                               me=bool(p["me"][i,j]),fresh=bool(p["fresh"][i,j]),
                               ob=bool(p["ob"][i,j]),hard=bool(p["hard"][i,j]),
                               finite_h=bool(np.isfinite(p["h"][i,j]))))
        require(covered.all(),"lost old expired witness")
    return row,counts,hist,events


def ranking(h):
    """Grouped precision-recall (step AP), AUROC with half credit for ties."""
    n,p=h.astype(np.float64).T
    q=n-p
    if not p.sum() or not q.sum():
        return None
    auc=np.dot(p,q.sum()-np.cumsum(q)+q/2)/(p.sum()*q.sum())
    ap=np.dot(p,np.cumsum(p)/np.maximum(np.cumsum(n),1))/p.sum()
    return dict(auc=float(auc),ap=float(ap))


def stratified(rows,hist):
    counts=np.sum(rows,axis=0)
    clean=counts[:6].sum(axis=0)
    n,p,l,f,fp,fl=map(int,clean[:6])
    require([n,p]==hist.sum(axis=0).tolist() and hist[0].sum()==0,"wrong ranking denominator")
    return dict(by_group={k:dict(zip(COUNTS,row.tolist())) for k,row in zip(BINS,counts)},
                no_expiry=dict(missing=n,scored=p,lost=l,fresh=f,fresh_scored=fp,fresh_lost=fl,
                               prevalence=p/n,smaller_deficit=ranking(hist),
                               fresh_first=ranking(np.array([[f,fp],[n-f,p-fp]]))))


def audit():
    index,hashes=bind()
    track=readbacks()
    n=len(track)-1
    require(n==index["count"],"missing frames")
    proof,=[p["source_status"]["probe_proof"] for p in track[1:] if p["source_status"]["probe_proof"]]
    focus=proof["missing_reader"]
    start=proof["version"]
    atoms=list(actual_atoms(track))
    gates=sorted({key for row in atoms for key in row["gates"]})
    gx,gy,channel,_=np.asarray(gates).T
    shape=(n+1,len(gates))
    fields={key:np.zeros(shape,dtype=bool) for key in ("me","v","fresh")}
    fields.update(score=np.full(shape,np.nan,dtype=np.float32),far=np.full(shape,-1,dtype=np.int16),
                  expired=np.full(shape,-1,dtype=np.int16))
    rows,changes=[],[]
    total=0
    previous=pending=None
    pairs=[]
    groups=[]
    expiry_changes=[]
    full_hist=np.zeros((2602,2),dtype=np.int64)
    late_hist=np.zeros_like(full_hist)
    with ZipFile(RUN/"rejection_cdr.zip") as z:
        for i in range(1,n+1):
            p=packet(z,index,i,track)
            a,b=(120+round(v/T.S) for v in p["xy"][:2])
            src,near,far,expired=context(p)
            total+=far.size
            if pending is not None:
                row,counts,hist,events=join(pending,p,a,b,far)
                pairs.append([i-1,*row])
                groups.append(counts)
                if events:
                    expiry_changes.append(dict(before=i-1,after=i,scored_centers=row[6],old_sites=events))
                full_hist+=hist
                if i-1>=start:
                    late_hist+=hist
            pending=prospective(p,a,b,far,expired)
            x,y=a-gx,b-gy
            valid=(x>=0)&(x<=240)&(y>=0)&(y<=240)
            for name in ("me","v","fresh"):
                fields[name][i,valid]=p[name][x[valid],y[valid]]
            fields["score"][i,valid]=p["s"][channel[valid],x[valid],y[valid]]
            core=(x>=DEPTH)&(x<=240-DEPTH)&(y>=DEPTH)&(y<=240-DEPTH)
            for name,image in (("far",far),("expired",expired)):
                fields[name][i,core]=image[x[core]-DEPTH,y[core]-DEPTH]
            if i<start:
                continue
            x,y,k=a-focus[0],b-focus[1],focus[2]
            require(min(x,y,240-x,240-y)>=DEPTH,"focus outside reconstructible crop")
            box=np.s_[x-DEPTH:x+DEPTH+1,y-DEPTH:y+DEPTH+1]
            current=tuple(image[box].copy() for image in (src,near,p["me"],p["fresh"],p["ob"]))
            if previous is not None and not np.array_equal(previous[0],current[0]):
                changes.append(transition(previous,current,i,focus))
            previous=current
            f,ex=int(far[x-DEPTH,y-DEPTH]),int(expired[x-DEPTH,y-DEPTH])
            value=float(p["s"][k,x,y])
            rows.append(dict(frame=i,me=bool(p["me"][x,y]),fresh=bool(p["fresh"][x,y]),
                             far=f,deficit=max(0,f-LIMIT),expired=ex,wire_v=bool(p["v"][x,y]),
                             score=value if np.isfinite(value) else None,
                             window_sources=int(current[0][W].sum()),halo_sources=int(current[0].sum()-current[0][W].sum())))
    # All predictors above are closed before the next-frame join. Never train or choose motion here.
    for before,after in zip(rows,rows[1:]):
        before["next_valid"]=after["wire_v"]
        before["next_scored"]=after["score"] is not None
    rows[-1].update(next_valid=None,next_scored=None)
    missing=[r for r in rows[:-1] if r["me"] and not r["wire_v"]]
    joined=Counter((r["fresh"],r["next_scored"]) for r in missing)
    cohort=recovered(atoms,gates,fields,start)
    names=["current_missing","next_scored","next_unmeasured","current_fresh","current_fresh_next_scored",
           "current_expiry_any","current_expiry_next_scored","next_scored_and_next_fresh","current_expiry_and_deficit"]
    def sums(offset):
        return dict(zip(names,np.asarray(pairs[offset-1:],dtype=np.int64)[:,1:].sum(axis=0).tolist()))
    return dict(run=RUN.name,source_hashes=hashes,frames=n,interior_cells_checked=total,
                context_mismatches=0,focus=focus,focus_frames=[start,n],fresh_missing_frames=[r["frame"] for r in missing if r["fresh"]],
                missing_to_next_scored={str(key):v for key,v in sorted(joined.items())},
                observations=rows,context_changes=changes,executed=cohort,
                predictors=dict(groups=BINS,columns=COUNTS,whole=stratified(groups,full_hist),
                    since_probe=stratified(groups[start-1:],late_hist),per_frame=[g.tolist() for g in groups],
                    expiry_recoveries=expiry_changes,
                    note="Entry i uses frame i+1 to predict frame i+2 (zero-based). First six bins require zero expiry. Expiry-only means far <= 260. Lost measurements remain negatives. AUC ties count half, AP groups equal scores. Changes at old expired locations are evaluated only for scored windows and any flags can overlap."),
                all_measured_unscored=dict(columns=["frame",*names],pairs=pairs,whole=sums(1),since_probe=sums(start),
                  population="All currently measured XY without a score in the inner 179 x 179 crop. Next labels use fixed world XY. Final frame censored. Adjacent observations overlap."),
                limits="Interior 179x179 only. No logits, unmasked scores, latches, or future decision recomputation. A gate's earlier local mask does not imply a planner attempted the action. Retrospective executed visits are not an online candidate menu or independent trials.")


if __name__=="__main__":
    print(json.dumps(audit(),allow_nan=False,separators=(",",":")))
