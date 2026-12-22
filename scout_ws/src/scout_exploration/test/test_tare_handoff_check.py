"""Synthetic contract fixtures only. No sensor maps, planning results, or measured evidence."""
from copy import deepcopy
from math import cos,sin

import pytest
from tare_handoff_check import verify_handoffs,_chart,_rule


def case(mode="first_translation",reject=False):
    """Hand-constructed protocol trace: six pivots then a move, or a long straight."""
    plans,track,native=[],[],[]
    prefix=None
    straight=mode=="same_lattice"
    pose=[0.,0.,0.]
    state,d,w="idle",0.,0.
    for v in range(1,13):
        track.append(dict(odom_xyyaw=pose,state=state,signed_m=d,turn_rad=w))
        fb=None
        if v>1:
            prev=plans[-1]
            prior=prev["navigation"]
            h=prior["handoff"]
            failed=bool(prev["tare"]["goal"] and not prior["ok"])
            fb=dict(version=v-1,ok=prior["ok"],status=prior["status"],failed=failed,
                    source_frame=prev["tare"]["source_frame"],execution=dict(state=state),
                    **{k:h[k] for k in ("pending_source","motion_source","permit_source")})
            if failed:
                fb.update(reset_routing_group=fb["source_frame"],cancelled_pending=h["pending_source"],
                          failed_motion_source=h["motion_source"])
                native.append(dict(index=v-1,event="reset_requested",feedback=deepcopy(fb)))
        reset=bool(fb and fb["failed"])
        s=5*(v//5) if v>=5 and not reset else None
        if s==v:
            # The second non-straight group points due east from its scan-start optical axis.
            goal=[4.,0.,0.] if v==5 or straight else [5.,.1725*sin(.48),0.]
            sensor=[goal[0]+.1725,goal[1],0.]
        elif s is None:
            goal=sensor=None
        p=dict(index=v,source_frame=s,valid_through=s+4 if s else None,goal=goal,sensor_xyz=sensor,
               state=("new" if s==v else "held") if s else ("wait_reselection" if reset else "await_first"),
               reset=reset,previous_feedback=fb)
        ok=bool(s) and not (reject and v==11)
        if prefix and d:
            prefix=dict(prefix,translated=True)
        last=prefix
        hard=[40,30] if reject and v==11 else None
        if not s:
            rule="no_goal"
        elif hard:
            rule="withdraw"
        elif v==5:
            rule="replace"
        elif v==10 or v==11 and not straight:
            rule=mode
        elif v==12 and not straight:
            rule="apply_latest"
        else:
            rule="normal"
        kept=rule==mode
        intermediate=ok and (straight or v<12)
        route=[]
        word=""
        if intermediate:
            if straight:
                route,word=[pose,[.6,0.,0.]],"F"
            else:
                pivot=[[0.,0.,.72]] if v<=10 else []
                end=[.4*cos(.72),.4*sin(.72),.72]
                route,word=[pose,*pivot,end],"+F" if pivot else "F"
        elif ok:
            route=[pose]  # Last reply has no execution readback.
        if v==5:
            prefix=dict(issued=5,source=5,through=9,exact_goal=goal,key=[100,0,0],
                        first_due=5 if straight else 11,translated=False,queued=None)
        elif not intermediate:
            prefix=None
        elif kept and not straight:
            prefix=dict(prefix,queued=s)
        pending=prefix["queued"] if prefix else None
        h=dict(mode=mode,rule=rule,authorized=ok,transferred=kept,live_through=p["valid_through"],
               original_goal_hard=hard,original_dispatch=last,current_dispatch=prefix,
               permit_source=s if ok else None,pending_source=pending,replaced_pending=None,
               pending_cancelled=10 if hard else None,applied_source=s if ok and not pending else None,
               motion_source=(5 if intermediate else s) if ok else None)
        nav=dict(version=v,handoff=h,ok=ok,status="allow" if ok else "deny",word=word,
                 intermediate=intermediate,revalidated=intermediate and v>5,prefix_source="measured_hub",
                 requested_goal=goal,final_goal=goal,lattice_goal=([100*.04,0.,0.] if s==5 or straight
                    else [125*.04,2*.04,0.]) if s else None)
        plans.append(dict(navigation=nav,tare=p,path=route))
        d,w=(.06,0.) if ok and (straight or v==11) else ((0.,.12) if ok else (0.,0.))
        state="tracking" if ok else "stopped"
        pose=[pose[0]+d*cos(pose[2]),pose[1]+d*sin(pose[2]),pose[2]+w]
    return deepcopy(plans),track,native


def test_first_translation_keeps_until_ack_then_applies_latest():
    plans,track,native=case()
    out=verify_handoffs(plans,track,"first_translation",native=native)
    assert out["retained_versions"]==[10,11] and out["intervals"]==11
    assert out["attempted_but_not_retained"]==[] and "apply_latest" not in out["rules"]
    assert verify_handoffs(plans[:10],track[:10],"first_translation")["retained_versions"]==[]


def test_same_lattice_has_moved_and_does_not_queue():
    plans,track,native=case("same_lattice")
    assert verify_handoffs(plans,track,"same_lattice",native=native)["retained_versions"]==[10]
    assert plans[9]["navigation"]["handoff"]["current_dispatch"]["translated"]


@pytest.mark.parametrize("version,field,wrong",[
    (5,"rule","normal"),(10,"rule","replace"),(10,"pending_source",5),
    (10,"applied_source",10),(11,"replaced_pending",10),(11,"pending_cancelled",10),
    (12,"rule","normal"),(12,"motion_source",5),(12,"transferred",True)])
def test_reject_wrong_handoff_fields(version,field,wrong):
    plans,track,_=case()
    plans[version-1]["navigation"]["handoff"][field]=wrong
    with pytest.raises(ValueError):
        verify_handoffs(plans,track,"first_translation")


def test_reject_wrong_keys_and_deadline_or_goal():
    for name in ("key","first_due","goal","lattice"):
        plans,track,_=case()
        if name=="goal":
            plans[9]["tare"]["sensor_xyz"][0]+=.04
        elif name=="lattice":
            plans[9]["navigation"]["lattice_goal"][0]-=.04
        else:
            plans[4]["navigation"]["handoff"]["current_dispatch"][name]=([100,0,1] if name=="key" else 12)
        with pytest.raises(ValueError):
            verify_handoffs(plans,track,"first_translation")


def test_denial_needs_stop_then_native_reset():
    plans,track,native=case(reject=True)
    out=verify_handoffs(plans,track,"first_translation",native=native)
    assert out["retained_versions"]==[10] and out["rules"]["withdraw"]==1
    for field in ("failed_motion_source","cancelled_pending","reset_routing_group"):
        bad=deepcopy(plans)
        bad[-1]["tare"]["previous_feedback"][field]=5
        with pytest.raises(ValueError):
            verify_handoffs(bad,track,"first_translation")
    with pytest.raises(ValueError):
        verify_handoffs(plans,track,"first_translation",native=[])
    track[-1]["state"]="fault"
    with pytest.raises(ValueError):
        verify_handoffs(plans,track,"first_translation",native=native)


def test_fault_is_not_a_declared_refusal():
    plans,track,_=case()
    track[10].update(state="rejected",turn_rad=0.)
    with pytest.raises(ValueError):
        verify_handoffs(plans,track,"first_translation")


def test_nonrenewal_and_heading_wrap():
    p=dict(state="new",reset=False,goal=[1.,0.,0.])
    old=dict(queued=10,first_due=15,issued=5,translated=False)
    assert _rule("first_translation",15,p,old,None,True,False)=="first_translation"
    assert _rule("first_translation",16,p,old,None,True,False)=="apply_latest"
    assert _chart([.08,-.04,-3.141592653589793])[0]==[2,-1,8]
