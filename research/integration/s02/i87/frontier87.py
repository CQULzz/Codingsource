"""A disclosed 2-D opportunity proxy, not a simulated return or a confidence score."""
import math
from .contract87 import need, pose, finite, T

CELL = .04


def identity(cell):
    return 'direct4cm/%d/%d' % cell


def cells(api, page, kind):
    return frozenset((int(x), int(y)) for x, y in
        api.iter_cells(page, token=page['token'], now_ns=page['end_ns'], kind=kind))


class Frontier:
    """First unknown behind a contiguous line of directly supported 4 cm cells.

    World coordinates refer to the supplied centre of index (0,0). The half-open
    stream is clipped at the finite page. Unknown is never a traversable cell.
    """
    def __init__(self, *, direct, unknown, veto, seen, centre00):
        self.direct, self.unknown, self.veto = map(frozenset, (direct, unknown, veto))
        self.seen = frozenset(seen)
        need(not self.direct.intersection(self.veto | self.unknown), 'direct_mask_overlap')
        self.ox, self.oy = map(finite, centre00)
        self.cache = {}

    def at(self, p):
        x, y, yaw, _ = pose(p)
        x = (x + .1725*math.cos(yaw) - self.ox)/CELL + .5
        y = (y + .1725*math.sin(yaw) - self.oy)/CELL + .5
        # The horizontal approximation is omnidirectional at the packet endpoint.
        if (x, y) in self.cache:
            return self.cache[x, y]
        result = set()
        if (math.floor(x), math.floor(y)) not in self.direct:
            return frozenset()
        for k in range(1800):
            a = math.tau*k/1800
            dx, dy = math.cos(a), math.sin(a)
            ix, iy = math.floor(x), math.floor(y)
            sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
            tx = (ix + (sx > 0) - x)/dx if abs(dx) > 1.e-13 else math.inf
            ty = (iy + (sy > 0) - y)/dy if abs(dy) > 1.e-13 else math.inf
            ux = abs(1/dx) if abs(dx) > 1.e-13 else math.inf
            uy = abs(1/dy) if abs(dy) > 1.e-13 else math.inf
            while min(tx, ty)*CELL < 15.:
                if abs(tx-ty) < 1.e-11:
                    # Never claim LOS through two unmeasured corners.
                    if (ix+sx, iy) not in self.direct or (ix, iy+sy) not in self.direct:
                        break
                    ix, iy, tx, ty = ix+sx, iy+sy, tx+ux, ty+uy
                elif tx < ty:
                    ix, tx = ix+sx, tx+ux
                else:
                    iy, ty = iy+sy, ty+uy
                cell = (ix, iy)
                if cell in self.veto:
                    break
                if cell in self.direct:
                    continue
                if cell in self.unknown and cell not in self.seen:
                    result.add(identity(cell))
                break
        self.cache[x, y] = frozenset(result)
        return self.cache[x, y]

    def events(self, route):
        found = set()
        events = []
        for n, part in enumerate(route, 1):
            now = self.at(part['end'])
            events.extend([n*T, key] for key in sorted(now-found))
            found.update(now)
        return events
