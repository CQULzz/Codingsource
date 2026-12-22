"""Optional single-use recovery from a physically reached observation stop.

The reverse path is reconstructed from odometry. Neither a graph edge, an
earlier motion certificate nor a predicted observation authorizes travel.
"""
from math import ceil, cos, dist, hypot, pi, sin

from . import lattice as T
from .engine import check_motion, quantize, swept_cells
from .motion import advance, angle, centre, name
from .observation import BEAM_RADIUS, axis, history
from .terrain import world


def same(a,b):
    return dist(a[:2],b[:2]) < 1.e-10 and abs(angle(a[2]-b[2])) < 1.e-10


def measured_action(a,b):
    """Only an executable pure substep is admissible. Never smooth a corner."""
    length, turn = dist(a[:2],b[:2]), angle(b[2]-a[2])
    if same(a,b):
        return 0.,0.
    if length < 1.e-10:
        if abs(turn) < 1.e-6 or abs(turn)>pi/2:
            return None
        cmd = 0.,turn
    else:
        if length <= 1.e-5:
            return None
        along = (b[0]-a[0])*cos(a[2])+(b[1]-a[1])*sin(a[2])
        cmd = (length if along>=0 else -length),0.
    return cmd if same(advance((*a[:3],0),cmd),b) else None


def audit(layer, a, b):
    cmd = measured_action(a,b)
    if not cmd or not any(cmd):
        return None,("ambiguous_substep",None)
    code = name(cmd)
    for pose,step in ((a,cmd),(b,(0.,0.))):
        check = check_motion(layer,(*pose[:3],0),step)
        if check[0]!="ok":
            return None,check[:2]
    # Recheck the exact serialized form as well: a lattice template may
    # conservatively require a larger envelope than the continuous segment.
    keys = set()
    cells = swept_cells([a,b],code,keys)
    cells.update(k[:2] for k in keys)
    cells.update(centre(k) for k in keys)
    missing = cells-layer.support
    if missing:
        return None,("unsupported_sweep",min(missing))
    gate = layer.gates(sorted(keys))
    return (code,None) if gate[0]=="ok" else (None,gate[:2])


def branch(layer, p, gear, old_centres, old_axes, retired):
    """Look for a reversible departure into a geometrically distinct view.

    This is an existence check. The planner must choose anew after arrival.
    A distinct laser axis does not imply any increase in measured terrain.
    """
    u = quantize(p)
    if not same(p,world(u)) or not layer.ok(u):
        return None
    start = (*u,gear)
    for turn in "+-":
        if not layer.ok(start,turn):
            continue
        v = T.next_state(start,turn)
        count = ceil(.24/(T.S*hypot(*T.V[v[2]])))
        for drive in "FR":
            word = turn+drive*count
            if (u,word) in retired:
                continue
            out = layer.replay(start,word,audit=True)
            if not out["ok"] or out["end"][:2] in old_centres:
                continue
            end = out["end"]
            nearest = min(dist(axis(world(end)),q) for q in old_axes)
            if nearest <= 2*BEAM_RADIUS+T.S/2**.5+T.S/4:
                continue
            back = layer.replay(end,T.invert(word),audit=True)
            if back["ok"] and back["end"][:3]==u:
                return dict(start=start,word=word,end=end,return_word=T.invert(word),
                            return_end=back["end"],axis_separation_m=nearest,
                            margin=min(out["margin"],back["margin"]),
                            prior_checks=out["prior_checks"]+back["prior_checks"])
    return None


class Recovery:
    def __init__(self,goal):
        self.goal = goal
        self.probe = self.active = self.hold = self.proof = None
        self.at_anchor = False
        self.exhausted = set()
        self.failures = {}
        self.retired = set()

    def attempts(self,e):
        """Suppress nearby observation stops while the failed direction lacks evidence.

        The actual goal and through routes are exempt. Recovered direction
        evidence can release neighboring stops, never a duplicate failed view.
        """
        m = e.mission
        avoid = set(e.observation_attempts) | self.exhausted
        radius = ceil(.40/T.S)
        for (x,y),key in self.failures.items():
            scores = m.scores.get(key[:2])
            if (scores is not None and float(scores[key[2]])>=.50
                    and m.low.get(key,1.)>=.50 and (*key,50) not in m.risk_keys):
                continue
            avoid.update((x+i,y+j) for i in range(-radius,radius+1)
                         for j in range(-radius,radius+1) if hypot(i,j)*T.S<.40)
        return avoid

    def remember(self, e, proof):
        self.probe = dict(issued=e.mission.version, origin=e.measured[:3],
                          endpoint=world(proof["end"]),reader=tuple(proof["missing_reader"]))
        self.proof = None

    def cancel(self, e, reason, detail=None):
        self.active = self.probe = None
        self.at_anchor = False
        self.hold = e.mission.version, reason, detail
        e.path = []
        e.intermediate = e.prefix_source = None
        if self.proof:
            self.proof = dict(self.proof, outcome=reason, detail=detail,
                              decision_version=e.mission.version)

    def feedback(self, e, state):
        if state in ("rejected","fault","failed","stopped","invalidated"):
            if self.active:
                self.cancel(e,"recovery_refused",state)
            elif self.probe and not same(e.measured,self.probe["endpoint"]):
                self.probe = None

    def _leg(self,e,points,word,status):
        m = e.mission
        self.active = m.version,points,word,status
        e.target,e.intermediate,e.prefix_source = e.goal,points[-1],"measured_retreat"
        return dict(ok=True,status=status,version=m.version,start=m.root,
                    measured_points=points,word=word)

    def begin(self,e):
        """Handle a previous measured retreat before the ordinary grid suffix."""
        m = e.mission
        if e.goal!=self.goal:
            e.path = []
            e.intermediate = e.prefix_source = e.detours = None
            e.observation_attempts.clear()
            self.__init__(e.goal)
            return None
        if self.active:
            version,points,word,status = self.active
            now = e.measured[:3]
            if version==m.version:
                return self._leg(e,points,word,status)
            if same(now,points[0]):
                self.cancel(e,"recovery_stalled")
            elif not same(now,points[1]):
                self.cancel(e,"recovery_invalidated","unexpected_substep")
            else:
                points,word = [now]+points[2:],word[1:]
                if check_motion(m.layer,e.measured,(0.,0.))[0]!="ok":
                    self.cancel(e,"recovery_invalidated","unsafe_stop")
                elif not word:
                    self.active = None
                    self.at_anchor = True
                    self.proof = dict(self.proof,outcome="anchor_measured",arrival=m.version)
                    e.path = []
                    e.intermediate = e.prefix_source = None
                else:
                    for a,b,code in zip(points,points[1:],word):
                        checked,bad = audit(m.layer,a,b)
                        if checked!=code:
                            self.cancel(e,"recovery_invalidated",bad or "command_mismatch")
                            break
                    else:
                        return self._leg(e,points,word,"revalidated")
        if self.hold and self.hold[0]==m.version:
            e.target = e.goal
            return dict(ok=False,status=self.hold[1],why=self.hold[2])
        return None

    def resolve(self,e,plan):
        """Consume a stop once, only after odometry and ordinary planning agree."""
        if self.at_anchor and self.proof and plan["ok"] and e.intermediate:
            # Reserve this observation stop once. A rejected or withdrawn
            # alternative must not bounce back into an identical request.
            xy = quantize(e.intermediate)[:2]
            if e.detours:
                e.detours.dead_ends.add(xy)
            self.proof = dict(self.proof, alternate_version=e.mission.version,
                              alternate=e.intermediate, alternate_kind=e.prefix_source)
        self.at_anchor = False
        if plan["ok"] and e.prefix_source=="sensor_probe":
            self.remember(e,plan["probe_proof"])
            return plan
        probe = self.probe
        if not probe:
            return plan
        m = e.mission
        if m.version<=probe["issued"] or not same(e.measured,probe["endpoint"]):
            if m.version>probe["issued"]:
                self.probe = None
            return plan
        self.probe = None
        if plan.get("status")!="no_verified_prefix" or same(e.measured,probe["origin"]):
            return plan
        endpoint = quantize(probe["endpoint"])[:2]
        if endpoint in self.exhausted:
            return plan
        self.exhausted.add(endpoint)
        self.failures[endpoint] = probe["reader"]
        if e.detours:
            e.detours.dead_ends.add(endpoint)
        self.proof = dict(probe,decision_version=m.version,outcome="no_verified_return")
        track = e.trajectory
        if len(track)!=m.version or not same(track[probe["issued"]-1],probe["origin"]):
            return plan
        old_centres = {quantize(p)[:2] for p in track}
        old_axes = list(history(track))
        points,word = [e.measured[:3]],""
        gear = e.measured[3]
        for j in range(m.version-2,probe["issued"]-2,-1):
            p = track[j]
            if same(points[-1],p):
                continue
            code,bad = audit(m.layer,points[-1],p)
            if bad:
                self.proof.update(blocked_step=j+1,detail=bad)
                return plan
            gear = 1 if code=="F" else -1 if code=="R" else gear
            points.append(p)
            word += code
            option = branch(m.layer,p,gear,old_centres,old_axes,self.retired)
            if option:
                self.retired.add((option["start"][:3],option["word"]))
            if option or j==probe["issued"]-1 or same(p,probe["origin"]):
                self.proof.update(anchor_version=j+1,anchor=p,branch=option,
                                  retired_branches=len(self.retired),exhausted_stops=len(self.exhausted),
                                  outcome="branch_return" if option else "safe_return_only")
                return self._leg(e,points,word,"verified_prefix")
        return plan
