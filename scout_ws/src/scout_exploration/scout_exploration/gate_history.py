"""Monitor only the exact atom/stop/ingress checks of a failed remote attempt.

A map revision, score jitter above threshold, or another cell cannot re-arm
this route. Clear it only after observing a failed necessary check and a
later complete pass. Re-arming never grants movement.
"""
from scout_navigation.engine import check_motion


def blocked(layer, watch):
    for i,(p,step) in enumerate(watch["ingress"]):
        why,key,_=check_motion(layer,p,step)
        if why!="ok":
            return dict(section="ingress",atom=i,reason=why,key=key)
    for section,u,w in (("local",watch["root"],watch["head"]),("intent",watch["end"],watch["tail"])):
        proof=layer.replay(u,w)
        if not proof["ok"]:
            return dict(section=section,atom=proof["index"],reason=proof["reason"],key=proof["key"])
    return None


def refresh(engine):
    m=engine.mission
    for key,watch in list(engine.failed.items()):
        if watch.get("checked")==m.version:
            continue
        watch["checked"]=m.version
        denial=blocked(m.layer,watch)
        prior=watch.get("lost")
        if denial is not None and not prior:
            watch["lost"]=dict(version=m.version,**denial)
            engine.gate_events.append(dict(kind="withdrawn",attempt_key=key,**watch["lost"]))
        elif denial is None and prior:
            engine.gate_events.append(dict(kind="restored",version=m.version,attempt_key=key,
                                           withdrawal=prior))
            del engine.failed[key]


def remember(engine,trip,start):
    engine.failed[trip["attempt_key"]]=dict(root=start,head=trip["head"],end=trip["end"],
        tail=trip["tail"],ingress=engine.relay_entrance)
    refresh(engine)
