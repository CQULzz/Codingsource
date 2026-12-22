"""Opt-in passive hooks for the single-threaded exploration study.

Call snapshot(engine) immediately before ingest, then record(engine, status,
snapshot) after plan. Neither function opens a file, changes an edge, asks for a
plan, sends a command, nor observes anything outside the current task.
"""
from .path_value import digest, evidence_digest


def history(engine):
    m=engine.mission
    h=getattr(m,"_scout_exploration",None)
    return dict(serial=getattr(h,"serial",0),reported=getattr(h,"reported",0),
                cooldown=sorted(getattr(h,"cooldown",{}).items()),
                retry=sorted(getattr(h,"retry",{}).items()),
                last_feedback=dict(getattr(h,"last_feedback",{})))


def snapshot(engine):
    """Capture the edges which refresh will drop, and identify the issued plan."""
    g=engine.graph
    decision=engine.decision or {}
    plan=decision.get("plan") or {}
    edges={} if g is None else {(s,t):e["word"] for (s,t),e in g.edges.items() if e["ok"]}
    selected={(a["start"],a["target"]) for a in plan.get("segments",())}
    return dict(version=engine.mission.version if engine.mission else 0,
                decision_id=decision.get("decision_id"),history=history(engine),
                edges=edges,selected=selected,remaining=getattr(engine,"word","") if engine.path else "")


def record(engine,status,previous):
    """Serialize one compact row, including fresh refusals and withdrawn edges."""
    m,g=engine.mission,engine.graph
    if previous["version"]+1!=status["version"] or status["version"]!=m.version or g.version!=m.version:
        raise ValueError("study snapshot or report belongs to a different map")
    d=engine.decision or {}
    if engine.mode!="exploration" or d and d["policy"]!=engine.policy:
        raise ValueError("use study hooks only for the agreed exploration policy")
    links=[]
    for event in g.feedback:
        if event["status"]!="withdrawn":
            continue
        key=event["start"],event["target"]
        if event["old_version"]!=previous["version"] or key not in previous["edges"]:
            raise ValueError("withdrawn edge without a matching version and word")
        # An edge can have already been traversed, or the ingress can be
        # invalidated independently. Never infer causality from membership.
        links.append(dict(**event,word=previous["edges"][key],on_selected_plan=key in previous["selected"]))
    if len(links)!=status["changes"].get("withdrawn",0):
        raise ValueError("withdrawal count mismatch")
    fresh=status.get("decision_version")==m.version
    fresh_or_denied=fresh or not status["ok"]
    audit=d.get("route_audit") or d.get("traditional_audit") or {}
    row=dict(version=m.version,stamp_ns=m.ns,policy=engine.policy,decision_id=status.get("decision_id"),
             fresh=fresh,status=status["status"],ok=status["ok"],withdrawn=links,
             previous_decision_id=previous["decision_id"],previous_remaining=previous["remaining"],
             history_before=previous["history"],history_after=history(engine))
    if fresh_or_denied:
        first=[{k:f[k] for k in ("start","goal","status","causes") if k in f}
               for f in d.get("failures",()) if f["start"]==m.root]
        menu=audit.get("menu")
        if menu is None:
            menu=dict(root=m.root,ports=d.get("ports",[]),bootstrap=d.get("bootstrap",False),
                      proposed=d.get("proposals",[]),budget_ns=d.get("budget_ns"),
                      ingress=engine.bridge["points"] if engine.bridge else None,
                      first=[{k:c[k] for k in ("goal","end","gain","ns","margin")} for c in d.get("candidates",())])
        row.update(evidence_sha256=audit.get("evidence_sha256") or evidence_digest(m),
                   menu_sha256=digest(menu),first_failures=first,denied_menu=menu if not status["ok"] else None,
                   causes=d.get("causes",[]),why=status.get("why"),cooling_sites=d.get("cooling_sites",0),
                   failures=d.get("failures",[]),raw_trials=d.get("continuation_trials",0))
        if not status["ok"]:
            row["denied_ranking"]=audit.get("ordered",audit.get("ordered_indices",[]))
    return row
