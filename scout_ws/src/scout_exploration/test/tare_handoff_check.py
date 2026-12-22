"""Verify live dispatch proofs separately from the TARE group and wire audits."""
from collections import Counter
from math import atan2, cos, dist, remainder, sin, tau
from tunnel_wire import first_motion


# Reconstruct the 16-heading, 4 cm chart from the registered lattice directions.
# No imports from the running adapter, planner, or ROS are needed here.
_HEADINGS = tuple(atan2(y,x) for x,y in (
    (1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
    (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1)))


def _chart(goal):
    x,y,a=goal
    h=min(range(16),key=lambda i:abs(remainder(a-_HEADINGS[i],tau)))
    key=[round(x/.04),round(y/.04),h]
    return key,[key[0]*.04,key[1]*.04,_HEADINGS[h]]


def _rule(mode,v,p,old,key,tracking,blocked):
    """Independently derive intent. A fresh route can still follow a rejected suffix."""
    if p["goal"] is None:
        return "no_goal"
    if p["reset"] or not tracking:
        return "replace"
    if blocked:
        return "withdraw"
    pending=old and old["queued"] is not None
    if pending and (old["translated"] or old["first_due"] is None or v>old["first_due"]):
        return "apply_latest"
    if not pending and p["state"]=="held":
        return "normal"
    if old and old["first_due"] is not None:
        if mode=="same_lattice" and old["key"]==key:
            return mode
        if mode=="first_translation" and not old["translated"] and old["issued"]<=v<=old["first_due"]:
            return mode
    return "replace"


def verify_handoffs(plans,track,mode,*,native=None):
    """Use acknowledged intervals only. Never infer a move from the terminal reply."""
    def need(value,why):
        if not value:
            raise ValueError(why+" at v"+str(v))

    def close(a,b):
        return dist(a[:2],b[:2])<2.e-7 and abs(remainder(a[2]-b[2],tau))<2.e-7

    def deadline(path):
        pose,idx=path[0],1
        for tick in range(150):
            idx,d,w=first_motion(pose,path,idx)
            if d:
                return v+tick
            if not w:
                break
            pose=(*pose[:2],remainder(pose[2]+w,tau))
        return None

    v=0
    need(mode in ("refresh","same_lattice","first_translation") and len(plans)==len(track)>1,
         "wrong experiment")
    resets={}
    if native is not None:
        for event in native:
            if event["event"]=="reset_requested":
                n=event["index"]
                need(type(n) is int and 1<=n<len(plans) and n not in resets,"invalid reset request")
                resets[n]=event["feedback"]
    last=None
    counts=Counter()
    carried=[]
    fallback=[]
    for v,(item,q) in enumerate(zip(plans,track),1):
        row=item["navigation"]
        p,h=item["tare"],row["handoff"]
        current=h["current_dispatch"]
        s=p["source_frame"]
        need(v==row["version"]==p["index"] and h["mode"]==mode and h["authorized"] is row["ok"]
             and h["live_through"]==p["valid_through"] and h["permit_source"]==(s if row["ok"] else None)
             and type(row["ok"]) is bool and row["ok"]==bool(item["path"]) and type(p["reset"]) is bool,
             "unbound handoff")
        if last is not None and q["state"]=="tracking" and q["signed_m"]!=0.:
            last=dict(last,translated=True)
        need(last==h["original_dispatch"],"changed source history")
        tracking=False
        if v==1:
            need(p["previous_feedback"] is None and not p["reset"],"unbound initial feedback")
        else:
            prev=plans[v-2]
            old_row=prev["navigation"]
            old=old_row["handoff"]
            fb=p["previous_feedback"]
            tracking=bool(old_row["ok"] and q["state"]=="tracking" and prev["path"])
            failed=bool(prev["tare"]["goal"] and not old_row["ok"])
            need(fb["version"]==v-1 and fb["execution"]["state"]==q["state"]
                 and fb["ok"] is old_row["ok"] and fb["status"]==old_row["status"]
                 and fb["source_frame"]==prev["tare"]["source_frame"]
                 and all(fb[k]==old[k] for k in ("pending_source","motion_source","permit_source")),
                 "misattributed feedback")
            need(fb["failed"] is failed and p["reset"] is failed,"unexpected or missing reset")
            if native is not None:
                need((v-1 in resets)==failed and (not failed or resets[v-1]==fb),"wrong native reset receipt")
            if failed:
                need(fb["reset_routing_group"]==fb["source_frame"] and fb["cancelled_pending"]==old["pending_source"]
                     and fb["failed_motion_source"]==old["motion_source"],"failure did not clear the live assignment")
            else:
                need(not any(k in fb for k in ("reset_routing_group","failed_motion_source","cancelled_pending")),
                     "unexpected failure attribution")
        key=None
        if p["goal"] is not None:
            need(type(s) is int and s>=5 and s%5==0 and s<=v<=s+4==p["valid_through"]
                 and p["state"]==("new" if s==v else "held") and p["goal"]==row["requested_goal"]==row["final_goal"],
                 "expired or replaced native proposal")
            if s==v:
                # The world cloud starts at the previous readback, not at this scan's end.
                x,y,a=track[v-2]["odom_xyyaw"]
                axis=(x+.1725*cos(a),y+.1725*sin(a))
                px,py,_=p["sensor_xyz"]
                heading=atan2(py-axis[1],px-axis[0])
                expected=(px-.1725*cos(heading),py-.1725*sin(heading),heading)
                need(dist(axis,(px,py))>=1.e-8 and close(p["goal"],expected),"wrong native waypoint conversion")
            else:
                need(not p["reset"] and all(p[k]==prev["tare"][k] for k in
                     ("source_frame","valid_through","sensor_xyz","goal")),"changed held target")
            key,lattice=_chart(p["goal"])
            need(row["lattice_goal"]==lattice,"wrong quantized pose")
        else:
            need(not row["ok"] and not item["path"] and s is None and p["valid_through"] is None
                 and p["state"] not in ("new","held"),"motion without a live proposal")
        hard=h["original_goal_hard"]
        need(hard is None or (last and len(hard)==2 and all(type(n) is int for n in hard)),
             "unbound original goal veto")
        rule=_rule(mode,v,p,last,key,tracking,hard is not None)
        need(h["rule"]==rule,"wrong handoff rule")
        pending=last["queued"] if last else None
        need(h["pending_cancelled"]==(pending if p["reset"] or not row["ok"] or not tracking else None)
             and h["replaced_pending"]==(pending if pending!=s else None),"wrong pending disposition")
        kept=h["transferred"]
        transfer=rule in ("same_lattice","first_translation")
        need(kept is (transfer and row["revalidated"]),"wrong cross-group handoff flag")
        if row["revalidated"]:
            need(tracking and rule in ("normal","same_lattice","first_translation") and row["ok"],
                 "forbidden suffix reuse")
            old_path,route=prev["path"],item["path"]
            diff=len(old_path)-len(route)
            need(diff in (0,1) and close(route[0],q["odom_xyyaw"]) and route[1:]==old_path[diff+1:]
                 and row["word"]==old_row["word"][diff:] and hard is None,"unverified or substituted suffix")
            if kept:
                need(last and last["first_due"] is not None and current and row["intermediate"]
                     and row["prefix_source"] in ("measured_hub","prior_boundary")
                     and h["motion_source"]==last["source"],"unbound transferred route")
                if mode=="first_translation":
                    need(not last["translated"] and v<=last["first_due"] and current==dict(last,queued=s),
                         "renewed, overdue or already translated")
                else:
                    need(last["key"]==key and current==last,"lattice mismatch")
            else:
                need(last==current and (not last or last["queued"] is None),"undisclosed reuse")
        elif row["ok"] and row["intermediate"]:
            need(current==dict(source=s,through=s+4,issued=v,exact_goal=p["goal"],key=key,
                               first_due=deadline(item["path"]),translated=False,queued=None),
                 "incorrect new dispatch")
        else:
            need(current is None,"orphan dispatch")
        queued=current["queued"] if current else None
        need(h["pending_source"]==queued and h["applied_source"]==(s if row["ok"] and not queued else None)
             and h["motion_source"]==((current["source"] if current else s) if row["ok"] else None),
             "wrong source attribution")
        if v<len(track):
            counts[rule]+=1
            if kept:
                carried.append(v)
            elif transfer:
                fallback.append(v)
            actual=track[v]
            if row["ok"]:
                idx,d,w=first_motion(q["odom_xyyaw"],item["path"],1)
                need(actual["state"]==("reached" if idx==len(item["path"]) else "tracking"),
                     "unacknowledged authorized action or execution fault")
                need(dist((d,w),(actual["signed_m"],actual["turn_rad"]))<2.e-7,
                     "transmitted motion differs from actual readback")
            else:
                need(actual["state"]=="stopped" and actual["signed_m"]==actual["turn_rad"]==0.,
                     "nonzero or faulted refusal")
        last=current
    return dict(mode=mode,intervals=v-1,rules=dict(counts),retained_versions=carried,
                attempted_but_not_retained=fallback,terminal_proposal_excluded=True)
