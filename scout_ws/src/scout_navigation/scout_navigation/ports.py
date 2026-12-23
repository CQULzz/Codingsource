"""Boolean heading-port maintenance only. Paths and edge proofs stay on the live Layer."""
from collections import Counter
from functools import lru_cache, reduce
from math import hypot
from operator import and_
from typing import NamedTuple

import numpy as np

from . import lattice as T
from .motion import template
from .storage import SIZE
from .terrain import Layer


HEADINGS = tuple(range(16))


class Certificate(NamedTuple):
    heads: tuple
    tests: int
    supported: int
    missing: int
    positive: tuple
    negative: tuple


@lru_cache(maxsize=1)
def _geometry():
    """Bit i represents one local world cell, with the packed tile's row stride."""
    shapes = {(h, c): template(h, c) for h in HEADINGS for c in 'SFR+-'}
    r = max(abs(i) for shape in shapes.values() for xy in shape[2] for i in xy)
    if r >= SIZE or any(shapes[h, 'S'][1] for h in HEADINGS):
        raise ValueError("unsupported port template bounds or directional stop")
    width = SIZE + 2*r
    masks = {key: sum(1 << ((y+r)*width + x+r) for x, y in shape[2])
             for key, shape in shapes.items()}
    common = {group: reduce(and_, (masks[h, 'S'] for h in group))
              for group in (HEADINGS, (0, 8), (4, 12))}
    return r, width, (1 << (width*(2*r+1)))-1, masks, common


class PortIndex:
    """Keep one previous generation. No permits, margins or failure reasons are retained."""
    def __init__(self):
        self.radius, self.width, self.window, self.masks, self.common = _geometry()
        self.version = -1
        self.proofs, self.ranks = {}, {}
        self.labels, self.visited = {}, set()

    def begin(self, layer):
        layer.current()
        # This implementation targets the normal, unmetered ROS package. A
        # metered research layer must pay its original short-circuit sequence.
        if type(layer) is not Layer or layer is not layer.m.layer or hasattr(layer, "charge"):
            raise ValueError("ports requires the unmetered navigation layer")
        consecutive = self.version+1 == layer.version and getattr(self, "m", None) is layer.m
        if not consecutive:
            self.labels, self.visited = {}, set()
        self.layer, self.m, self.version = layer, layer.m, layer.version
        self.previous, self.proofs = self.proofs if consecutive else {}, {}
        self.before, self.ranks = self.ranks if consecutive else {}, {}
        self.tiles, self.stats = {}, Counter()
        self.field = "support" if self.m.prior else "direct"

    def rank(self, address, apron, blocks):
        """Only the four side strips can affect a capped cross; ignore corner noise."""
        apron[:16, :16] = apron[:16, -16:] = False
        apron[-16:, :16] = apron[-16:, -16:] = False
        signature = np.packbits(apron, bitorder="little").tobytes()
        old = self.before.get(address)
        if old is not None and old[0] == signature:
            self.ranks[address] = old
            for ij, row in old[1]:
                blocks[ij].append(row)
            self.stats["rank_reuse"] += 1
            return None
        rows = []
        self.ranks[address] = signature, rows
        self.stats["rank_rebuild"] += 1
        return rows

    def _packed(self, address):
        present = self.tiles.get(address)
        if present is not None:
            return present
        tx, ty = address
        r, w = self.radius, self.width
        support = np.zeros((w, w), dtype=bool)
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                tile = self.m.tiles.get((tx+i, ty+j))
                if tile is None:
                    continue
                x, y = i*SIZE+r, j*SIZE+r
                l, b = max(0, x), max(0, y)
                u, t = min(w, x+SIZE), min(w, y+SIZE)
                support[b:t, l:u] = tile[self.field][b-y:t-y, l-x:u-x]
        present = int.from_bytes(np.packbits(support, bitorder="little"), "little")
        self.tiles[address] = present
        self.stats["packed_tiles"] += 1
        return present

    def _valid(self, old, missing):
        # A previously failing action can remain blocked by any known witness.
        # No diagnostic uses that witness as the current first failing cell.
        if missing & old.supported or missing & old.missing != old.missing:
            self.stats["support_invalidated"] += 1
            return False
        gates = self.layer.gates
        if gates(old.positive)[0] != "ok" or any(gates((key,))[0] == "ok" for key in old.negative):
            self.stats["gate_invalidated"] += 1
            return False
        return True

    def _extract(self, x, y, group, missing):
        heads, positive, negative = [], set(), set()
        needed = witnesses = tests = 0
        moves = "FR+-" if group == HEADINGS else "FR"
        for h in group:
            tests += 1
            stop = self.masks[h, "S"]
            absent = missing & stop
            if absent:
                witnesses |= absent & -absent
                continue
            needed |= stop
            for c in moves:
                tests += 1
                motion = self.masks[h, c]
                absent = missing & motion
                if absent:
                    witnesses |= absent & -absent
                    continue
                needed |= motion
                passed = []
                for dx, dy, k, z in template(h, c)[1]:
                    key = x+dx, y+dy, k, z
                    if self.layer.gates((key,))[0] != "ok":
                        negative.add(key)
                        break
                    passed.append(key)
                else:
                    positive.update(passed)
                    heads.append(h)
                    break
        self.stats["port_rebuild"] += 1
        return Certificate(tuple(heads), tests, needed, witnesses,
                           tuple(sorted(positive)), tuple(sorted(negative)))

    def heads(self, xy, group=HEADINGS):
        self.layer.current()
        x, y = xy
        packed = self._packed((x//SIZE, y//SIZE))
        missing = ~(packed >> (x % SIZE+self.width*(y % SIZE))) & self.window
        if missing & self.common[group]:
            self.stats["common_rejection"] += 1
            self.stats["logical_port_tests"] += len(group)
            return ()
        key = xy, group
        old = self.proofs.get(key) or self.previous.get(key)
        if old is not None and self._valid(old, missing):
            proof = old
            self.stats["port_reuse"] += 1
        else:
            proof = self._extract(x, y, group, missing)
        self.proofs[key] = proof
        self.stats["logical_port_tests"] += proof.tests
        return proof.heads

    def unvisited(self, sites):
        visits = self.m.visited
        if not self.visited <= visits:
            self.labels = {}
        added = visits - self.visited
        radius = hypot(T.A, T.B)+T.S/2**.5+.100001
        labels = {}
        for xy in sites:
            old = self.labels.get(xy)
            if old is False:
                labels[xy] = False
                continue
            samples = visits if old is None else added
            labels[xy] = all(hypot(xy[0]-x, xy[1]-y)*T.S > radius for x, y in samples)
        self.labels, self.visited = labels, set(visits)
        return {xy for xy, yes in labels.items() if yes}
