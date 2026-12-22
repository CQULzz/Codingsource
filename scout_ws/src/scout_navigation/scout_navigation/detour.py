"""Optional observation detours for a single distant navigation goal."""
from math import atan2, dist, hypot, pi

from . import lattice as T
from .explore import frontier
from .motion import angle
from .storage import SIZE


class Detours:
    def __init__(self, goal):
        self.goal = goal
        self.dead_ends = set()
        self.proof = None

    def blocked(self, xy):
        # Never send a new observation stop into a previously exhausted patch.
        # This does not veto passing through or reaching the actual final goal.
        return any(dist(xy,q)*T.S < .40 for q in self.dead_ends)

    def choose(self, m, graph, target, tried):
        start = m.root
        self.dead_ends.add(start[:2])
        here = frontier(m,start[:2])
        sites = []
        for xy,heads,_ in graph.sites.values():
            x,y = xy
            if not heads or self.blocked(xy):
                continue
            if not m.tiles[x//SIZE,y//SIZE]["undriven"][y%SIZE,x%SIZE]:
                continue
            distance = dist(xy,start[:2])*T.S
            if not .40 <= distance <= 2.8:
                continue
            gain = frontier(m,xy)-here
            if not gain:
                continue
            progress = (dist(start[:2],target[:2])-dist(xy,target[:2]))*T.S
            # Relative detour length is the extra travel over a direct leg.
            # Gain is independent of arrival heading for a 360-degree laser.
            extra = max(0.,distance-progress)
            bearing = atan2(y-start[1],x-start[0])
            def closest(yaw):
                return min(heads,key=lambda h:(abs(angle(T.TH[h]-yaw)),h))
            options = tuple(dict.fromkeys((closest(bearing),closest(bearing+pi))))
            sites.append((-len(gain)/(distance+extra),xy,options,len(gain),progress,extra))
        best = None
        for _,xy,heads,gain,progress,extra in sorted(sites)[:5]:
            for h in heads:
                port = (*xy,h)
                leg = graph.plan(port,max_hybrid=1,hybrid_cap=120)
                if not leg["ok"]:
                    tried.append((port,leg["status"]))
                    continue
                end = leg["end"]
                back = T.invert(leg["word"])
                retreat = m.layer.replay(end,back,audit=True)
                if not retreat["ok"] or retreat["end"][:3] != start[:3]:
                    tried.append((port,"return_unverified"))
                    continue
                # Require a separate short extension, with its own stop and a
                # verified return. A first step straight back to the root is not an exit.
                proof = None
                for c in "FR":
                    dx,dy = T.V[h]
                    length = 1
                    while length*hypot(dx,dy)*T.S < .24:
                        length += 1
                    onward = c*length
                    q = m.layer.replay(end,onward,audit=True)
                    if not q["ok"] or dist(q["end"][:2],start[:2])<=dist(xy,start[:2]):
                        continue
                    undo = m.layer.replay(q["end"],T.invert(onward)+back,audit=True)
                    if undo["ok"] and undo["end"][:3] == start[:3]:
                        proof = dict(extension=onward, extension_end=q["end"], return_word=back,
                                     return_end=retreat["end"], extension_return_end=undo["end"])
                        break
                if proof is None:
                    tried.append((port,"no_reversible_exit"))
                    continue
                score = gain/(leg["ns"]*1.e-9+extra)
                rank = (-score,leg["ns"],port)
                if best is None or rank<best[0]:
                    proof.update(version=m.version,root=start,end=end,progress_m=progress,
                                 novel_frontier=gain,score=score,untouched_centre=True,
                                 avoided_stops=sorted(self.dead_ends),candidate_sites=len(sites))
                    best = rank,leg,proof
        if best is None:
            return None
        self.proof = best[2]
        return best[1]
