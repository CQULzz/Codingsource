"""One certified remote menu. Never give its unissued remainder to the tracker."""
from math import dist
from fractions import Fraction

from scout_navigation import lattice as T
from scout_navigation.engine import check_motion
from scout_navigation.motion import advance, angle
from scout_navigation.explore import frontier
from scout_navigation.terrain import world
from scout_exploration.policy import _history, MIN_STEP_M
from scout_exploration.path_value import (TICK, samples, ingress, views, union,
                                          evidence_digest, digest)
from .tick_bound import lower_ticks

MAX = 150
CAUSE = ["no_positive_gain_within_budget"]


def xy_trace(u, word):
    points = []
    for c in word:
        u = T.next_state(u, c)
        if c in "FR":
            points.append(u[:2])
    return digest(points)


def _certify(m, bridge, word):
    """Check original swept atoms, continuous entrance and physical substeps."""
    u = m.root
    proof = m.layer.replay(u, word, audit=True)
    if not proof["ok"]:
        return None
    p = bridge["points"][0]
    ticks = 1
    def track(p, d, a):
        nonlocal ticks
        while abs(d)>1.e-5 or abs(a)>1.e-6:
            step = max(-.06,min(.06,d)), max(-.12,min(.12,a))
            if check_motion(m.layer,p,step)[0] != "ok":
                return None
            p = advance(p,step)
            d -= step[0]
            a -= step[1]
            ticks += 1
        return p
    for command in bridge["actions"]:
        p = track(p,*command)
        if p is None:
            return None
    def match(q):
        return (dist(p[:2], world(q)[:2])<=1.e-8 and abs(angle(p[2]-world(q)[2]))<=1.e-8
                and p[3]==q[3])
    if not match(u):
        return None
    for c in word:
        p = track(p,*T.signed(u[2],c))
        u = T.next_state(u,c)
        if p is None or not match(u):
            return None
    if proof["end"] != u or check_motion(m.layer,p,(0.,0.))[0] != "ok":
        return None
    return dict(proof, ticks=ticks)


def _cuts(e, w, enter):
    m = e.mission
    u = m.root
    cooldown = _history(m).cooldown
    rows = []
    ticks = enter+1
    last_drive = max(w.rfind("F"), w.rfind("R"))+1
    for i,c in enumerate(w,1):
        u,elapsed,_ = samples(u,c)
        ticks += elapsed-1
        if ticks>MAX:
            break
        # Complete the terminal heading when the entire remaining word fits.
        # Otherwise do not strand a pivot-only tail or a non-serviceable hop.
        if ((i != len(w) and (c not in "FR" or i>=last_drive)) or
                not last_drive or dist(u[:2],m.root[:2])*T.S<=MIN_STEP_M):
            continue
        if any(expiry>m.version and dist(xy,u[:2])*T.S<=MIN_STEP_M for xy,expiry in cooldown.items()):
            continue
        if u[:2] not in m.direct or not m.layer.ok(u):
            continue
        rows.append((i,u,ticks))
    return rows


def _key(r):
    return (-Fraction(r["gain"],r["ticks"]),r["ticks"],-r["margin"],r["end"])


def picks(rows, nominal_index):
    p = next((j for j,r in enumerate(rows) if r["index"]==nominal_index),None)
    q = p
    if p is not None:
        ref = rows[p]
        # Both paths must follow the same sequences of translated XYs and predict
        # exactly the same set. A shorter suffix alone never justifies a slowdown.
        better = [j for j,r in enumerate(rows) if r["end"][2:]!=ref["end"][2:] and
                  r["left_ticks"]<ref["left_ticks"] and r["whole_ticks"]<=ref["whole_ticks"] and
                  all(r[k]==ref[k] for k in ("path_set_sha256","prefix_xy_sha256","tail_xy_sha256"))]
        if better:
            q = min(better,key=lambda j:(rows[j]["left_ticks"],rows[j]["ticks"],rows[j]["index"]))
    return dict(rolling=p,truncate=p,arrival=q)


def _build(e, specs, source):
    m,bridge = e.mission,e.bridge
    enter,entry_pts,_ = ingress(bridge,m.root)
    offers,checks = [],[]
    for j,(goal,w,margin,quoted,gain) in enumerate(specs):
        end,travel,points = samples(m.root,w)
        if end!=tuple(goal) or travel+enter!=quoted:
            raise ValueError("invalid remote route binding")
        visible = frontier(m,end[:2])
        check = dict(index=j, end=end, reason="no_remaining_view")
        checks.append(check)
        if not visible or not gain:
            continue
        if quoted<=MAX and source=="denial":
            raise ValueError("ordinary positive dispatch takes priority")
        intent = digest([end[:2],sorted(visible)])
        # A cooldown shift cannot evade this veto: the key excludes the cut,
        # the version, the score margin, and all unrelated map updates.
        attempt = digest([intent,m.root[:3],end,w])
        check.update(intent_key=intent,attempt_key=attempt)
        if attempt in e.failed:
            check["reason"]="failed_same_evidence"
            continue
        proof = _certify(m,bridge,w)
        if not proof or proof["ticks"]!=quoted or proof["end"]!=end:
            check["reason"]="full_route_unverified"
            continue
        pts = (points|entry_pts)-{m.root[:2]}
        predicted = union(views(m,pts),pts)
        if len(predicted)!=gain or not visible<=predicted:
            raise ValueError("unbound remote gain")
        if source=="denial" and abs(proof["margin"]-margin)>1.e-9:
            raise ValueError("remote gate margin differs from the menu")
        cuts = _cuts(e,w,enter)
        if not cuts:
            check["reason"]="no_legal_cut"
            continue
        last = cuts[-1]
        if (quoted-last[2]+int(last[0]<len(w)))>=e.progress.get(intent,float("inf")):
            check["reason"]="no_strict_progress"
            continue
        check["reason"]="offered"
        offers.append(dict(index=j,end=end,word=w,ticks=quoted,gain=gain,margin=proof["margin"],
                           cuts=cuts,intent_key=intent,attempt_key=attempt,
                           path_set_sha256=digest(sorted(predicted)),prior_checks=proof["prior_checks"]))
    nominal = min(offers,key=_key,default=None)
    remote = nominal["end"][:2] if nominal else None
    cut_xy = nominal["cuts"][-1][1][:2] if nominal else None
    rows = []
    for spec in offers:
        if spec["end"][:2]!=remote:
            continue
        clip = next((r for r in reversed(spec["cuts"]) if r[1][:2]==cut_xy),None)
        if clip is None:
            continue
        i,u,ticks = clip
        head,tail = spec["word"][:i],spec["word"][i:]
        prefix = m.layer.replay(m.root,head,audit=True)
        suffix = m.layer.replay(u,tail,audit=True)
        if not (prefix["ok"] and prefix["end"]==u and suffix["ok"] and suffix["end"]==spec["end"]):
            continue
        left = samples(u,tail)[1] if tail else 0
        if ticks+left!=spec["ticks"]+bool(tail):
            raise ValueError("incorrect acknowledgement count")
        if left>=e.progress.get(spec["intent_key"],float("inf")):
            continue
        pts = (samples(m.root,head)[2]|entry_pts)-{m.root[:2]}
        rows.append(dict(index=spec["index"],intent_key=spec["intent_key"],attempt_key=spec["attempt_key"],
            end=u,head=head,tail=tail,remote=spec["end"],ticks=ticks,left_ticks=left,
            whole_ticks=spec["ticks"],whole_gain=spec["gain"],local_gain=len(union(views(m,pts),pts)),
            legal_cuts=len(spec["cuts"]),margin=prefix["margin"],prior_checks=prefix["prior_checks"],
            remote_prior_checks=spec["prior_checks"],terminal_site=cut_xy in e.graph.sites,
            full_margin=spec["margin"],path_set_sha256=spec["path_set_sha256"],
            prefix_xy_sha256=xy_trace(m.root,head),tail_xy_sha256=xy_trace(u,tail),
            nominal_ns=prefix["ns"],remaining_margin=suffix["margin"]))
    chosen = picks(rows, nominal["index"] if nominal else None)
    book = dict(source=source,version=m.version,root=m.root,remote_xy=remote,cut_xy=cut_xy,
                new_route_queries=0,verified_full_routes=len(offers),rows=rows,checks=checks,
                picks=chosen,reason="ready" if chosen["truncate"] is not None else "blocked_or_no_progress")
    return dict(book,ledger_sha256=digest(book))


def offer(e,pending):
    m,d = e.mission,e.decision
    if not d or d["plan"] or d["version"]!=m.version or d.get("bootstrap") or not e.bridge:
        return None,None
    if (pending and m.version==pending["reached_version"]+1 and
            m.root[:3]==pending["end"][:3] and not e.bridge["word"] and
            pending["observed_gear"]["gear"]==pending["end"][3] and
            m.root[3] in (0,pending["end"][3])):
        tail = pending["tail"]
        end,ticks,pts = samples(m.root,tail)
        target = end[:2]
        if (end==pending["remote"] and ticks==pending["left_ticks"] and
                target in e.graph.sites and end[2] in e.graph.sites[target][1] and
                frontier(m,target) and m.layer.replay(m.root,tail)["ok"]):
            stops = pts-{m.root[:2]}
            gain = len(union(views(m,stops),stops))
            return _build(e,[(end,tail,0.,ticks,gain)],"reached"),None
    if pending:
        return None,None
    if d.get("causes")!=CAUSE:
        return None,None
    audit = d["route_audit"]
    menu = audit["menu"]
    if (menu["budget_ns"]!=MAX*TICK or menu["bootstrap"] or audit["ordered"] or
            tuple(menu["root"])!=m.root or digest(menu)!=audit["menu_sha256"] or
            audit["evidence_sha256"]!=evidence_digest(m) or
            digest(menu["ingress"])!=digest(e.bridge["points"])):
        raise ValueError("unbound rejection menu")
    enter = ingress(e.bridge,m.root)[0]
    # This guard includes near and cooling sites excluded by the ordinary menu.
    stations = views(m, e.graph.sites)
    for xy,heads,_ in e.graph.sites.values():
        if stations[xy] and any(enter+lower_ticks(m.root,(*xy,h,None))<=MAX for h in heads):
            return None,None
    return _build(e,menu["first"],"denial"),None


def issue(e,book,pick):
    m,d = e.mission,e.decision
    r = book["rows"][pick]
    if (book["version"]!=m.version or m.root!=book["root"] or d["plan"] or
            book["picks"][e.relay_mode]!=pick or
            digest({k:v for k,v in book.items() if k!="ledger_sha256"})!=book["ledger_sha256"]):
        raise ValueError("stale or altered relay")
    h = _history(m)
    end = r["end"]
    arc = dict(ok=True,method="verified_cut",version=m.version,start=m.root,end=end,
               target=(*end[:3],None),word=r["head"],ns=r["nominal_ns"],margin=r["margin"])
    plan = dict(arc,status="verified_prefix",task=m.task,segments=[arc],waypoints=[m.root,end],
                prior_checks=r["prior_checks"])
    if not d.get("route_audit"):
        menu = dict(root=m.root,ports=d.get("ports",[]),bootstrap=False,proposed=d.get("proposals",[]),
                    budget_ns=d["budget_ns"],ingress=e.bridge["points"],
                    first=[{k:c[k] for k in ("goal","end","gain","ns","margin")} for c in d.get("candidates",())])
        d["route_audit"] = dict(menu=menu,menu_sha256=digest(menu),evidence_sha256=evidence_digest(m),
                                ordered=[],fallback=True)
    remote_cells = sorted(frontier(m,r["remote"][:2]))
    trip = dict(r,source=book["source"],ledger_sha256=book["ledger_sha256"],
                start_measured_cells=len(m.measured_seen),remote_predicted_cells=remote_cells,
                remote_predicted_count=len(remote_cells),
                mode=e.relay_mode,start_version=m.version,base_status=d["status"],
                base_causes=d["causes"],base_menu_sha256=d["route_audit"]["menu_sha256"])
    h.serial += 1
    ns = r["ticks"]*TICK
    choice = dict(goal=arc["target"],end=end,next_goal=None,continuation="none",
                  gain=r["local_gain"],predicted_union=r["local_gain"],total_ns=ns,ns=ns,
                  control_ticks=r["ticks"],policy=e.policy,relay_mode=e.relay_mode,route_audit=d["route_audit"])
    d.update(plan=plan,choice=choice,decision_id=h.serial,session=h.session,
             relay=trip,status="selected",causes=[])
    return plan


def intent_loss(e,r):
    """Identify resolved direct evidence separately from loss of a view or route."""
    m = e.mission
    if not 0<=m.version-r["start_version"]<r["ticks"]:
        return "local_deadline"
    if all(tuple(xy) in m.measured_seen for xy in r["remote_predicted_cells"]):
        return "remote_measured"
    if not frontier(m,r["remote"][:2]):
        return "remote_view_lost"
    proof = m.layer.replay(r["end"],r["tail"])
    if not proof["ok"]:
        return "tail_" + proof["reason"]
    if proof["end"]!=r["remote"]:
        return "tail_binding_lost"
    return None


def still_valid(e,r):
    return intent_loss(e,r) is None
