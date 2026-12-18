"""Deterministic synthetic regression fixtures. Not a research scene or HT inference."""
import json

from . import Explorer, Mission, Roadmap
from .terrain import T, next_state

ROOT = (0, 0, 0, 0)
HIGH = (.9,)*8


def rect(left, right, bottom, top):
    return {(x, y) for x in range(left, right+1) for y in range(bottom, top+1)}


def observe(m, free, *, root=ROOT, veto=(), ns=0, readbacks=(), changed=None):
    scores = dict.fromkeys(free, HIGH)
    scores.update(changed or {})
    m.update(task=m.task, parent=m.version, ns=ns, root=root, direct=free, scores=scores,
             obstacles=veto, readbacks=readbacks)


def trace(root, word):
    states = [root]
    for c in word:
        states.append(next_state(states[-1], c))
    return states


def direction_cases():
    m = Mission("direction", ROOT)
    g = None
    cases = []
    for ns, (label, k, score) in enumerate([("original", 0, .9), ("unrelated", 2, .1),
                                            ("forward_low", 0, .1), ("restored", 0, .9)]):
        values = list(HIGH)
        values[k] = score
        observe(m, rect(-20, 100, -30, 30) if ns == 0 else (), ns=ns, changed={(49, 0): values})
        if g is None:
            g = Roadmap(m)
        plan = g.plan((72, 0, 0))
        cases.append(dict(case=label, gate=[49, 0, k, score], graph=g.summary(),
                          feedback=g.feedback, plan=plan))
    return cases


def narrow():
    # A width of 21 whole cells between the two hard obstacle runs.
    m = Mission("offset_opening", ROOT)
    observe(m, rect(-24, 120, -18, 50))
    g = Roadmap(m)
    old = g.plan((96, 0, 0))
    wall = rect(35, 37, -18, 10) | rect(35, 37, 32, 50)
    observe(m, (), veto=wall, ns=1)
    uniform = Roadmap(m, passages=False)
    plain = uniform.plan((96, 0, 0))
    plan = g.plan((96, 0, 0))
    return dict(opening_m=21*T.S, old=old, uniform=plain, plan=plan,
                graph=g.summary(), uniform_graph=uniform.summary(),
                feedback=g.feedback, portals=sorted(g.throats),
                wall_boxes=[[35, -18, 37, 10], [35, 32, 37, 50]],
                unvisited=sorted(g.unvisited))


def hybrid_case():
    m = Mission("both_axial_options_low", ROOT)
    observe(m, rect(-26, 50, -32, 32),
            changed={(24, 0): (.1,)+(.9,)*7, (0, 0): (.9,)*4+(.1,)+(.9,)*3})
    return Roadmap(m).plan((24, 0, 0))


def exploration(policy="pair", *, wall=True):
    # Only this observation callback knows the barrier. No recorded future is consumed.
    def scan(m, u, ns, samples):
        x, y = u[:2]
        left = max(-50, x-40) if wall else x-40
        free = rect(left, x+40, y-40, y+40)
        blocked = rect(-51, -51, y-40, y+40) if wall and x-40 <= -51 <= x+40 else set()
        observe(m, free, root=u, veto=blocked, ns=ns, readbacks=samples)

    m = Mission("rolling_observation", ROOT, sim_prior=True)
    scan(m, ROOT, 0, ())
    e = Explorer(m)
    steps = []
    for _ in range(2):
        decision = e.decide(policy=policy, shortlist=3)
        item = dict(before=m.history[-1], decision=decision, graph=e.graph.summary())
        steps.append(item)
        if decision["plan"] is None:
            break
        word, proof = e.graph.prefix(decision["plan"], 64)
        states = trace(m.root, word)
        if states[-1] != proof["end"]:
            raise AssertionError("readback disagrees with replay")
        scan(m, states[-1], m.ns+proof["ns"]+decision["sense_ns"], states[1:])
        item.update(executed_in_fixture=word, after=m.history[-1],
                    newly_seen=len(m.seen)-decision["observed"])
    return steps


def run():
    return dict(evidence="synthetic_mechanism_tests_only", cell_m=T.S,
                direction=direction_cases(), narrow=narrow(), hybrid=hybrid_case(),
                exploration={p: exploration(p) for p in ("pair", "gain", "rate")},
                no_wall=exploration("pair", wall=False))


if __name__ == "__main__":
    print(json.dumps(run(), indent=2, ensure_ascii=False, allow_nan=False))
