"""Sparse, world-registered tile storage. No interpolation or score aggregation."""
from collections.abc import Set
from operator import index

import numpy as np

SIZE = 128


class Cells(Set):
    """Set-compatible view of a single bit plane in the sparse mission grid."""
    def __init__(self, tiles, field):
        self.tiles, self.field = tiles, field
        self.count = None

    def __len__(self):
        if self.count is None:
            self.count = sum(np.count_nonzero(tile[self.field]) for tile in self.tiles.values())
        return self.count

    def __contains__(self, point):
        x, y = point
        tile = self.tiles.get((x//SIZE, y//SIZE))
        return tile is not None and bool(tile[self.field][y % SIZE, x % SIZE])

    def __iter__(self):
        for (i, j), tile in self.tiles.items():
            y, x = np.nonzero(tile[self.field])
            yield from zip((x+i*SIZE).tolist(), (y+j*SIZE).tolist())

    @classmethod
    def _from_iterable(cls, it):
        return set(it)

    def __rsub__(self, other):
        return {q for q in other if q not in self}


class Values(Cells):
    def get(self, point, default=None):
        x, y = point
        tile = self.tiles.get((x//SIZE, y//SIZE))
        if tile is not None and tile["scored"][y % SIZE, x % SIZE]:
            return tile["scores"][y % SIZE, x % SIZE]
        return default

    def __getitem__(self, point):
        a = self.get(point)
        if a is None:
            raise KeyError(point)
        return a


def update(tiles, x, y, me, ob, hard, fresh, scored, s):
    """A crop is stored in world [y,x] orientation with exact integer offsets."""
    for i in range((x-240)//SIZE, x//SIZE+1):
        for j in range((y-240)//SIZE, y//SIZE+1):
            if (i, j) not in tiles:
                tile = {key: np.zeros((SIZE, SIZE), dtype=bool) for key in
                        ("direct", "measured_seen", "seen", "hard", "veto", "scored")}
                tile["scores"] = np.empty((SIZE, SIZE, 8), dtype=s.dtype)
                tiles[i, j] = tile
            tile = tiles[i, j]
            ox, oy = i*SIZE, j*SIZE
            l, b = max(x-240, ox), max(y-240, oy)
            r, t = min(x+1, ox+SIZE), min(y+1, oy+SIZE)
            ix = np.s_[b-oy:t-oy, l-ox:r-ox]
            src = np.s_[x-r+1:x-l+1, y-t+1:y-b+1]

            def part(a):
                return a[src][::-1, ::-1].T

            tile["hard"][ix] |= part(hard)
            tile["veto"][ix] &= ~part(fresh)
            tile["veto"][ix] |= part(ob) | tile["hard"][ix]
            tile["measured_seen"][ix] |= part(me)
            tile["seen"][ix] |= part(me) | tile["hard"][ix]
            tile["direct"][ix] = part(me) & ~tile["veto"][ix]
            tile["scored"][ix] = part(scored)
            if tile["scores"].dtype != s.dtype:
                tile["scores"] = tile["scores"].astype(np.result_type(tile["scores"], s))
            tile["scores"][ix] = s[(slice(None), *src)][:, ::-1, ::-1].transpose(2, 1, 0)


def runs(tiles, field, transpose=False, *, width=None):
    """Convert contiguous tile runs to inclusive world intervals and merge seams."""
    rows = {}
    for (i, j), tile in sorted(tiles.items()):
        a = tile[field]
        if transpose:
            a, i, j = a.T, j, i
        diff = np.diff(a.astype(np.int8), axis=1, prepend=np.int8(0), append=np.int8(0))
        ys, xs = np.nonzero(diff)
        y0, left, end = ys[::2], xs[::2], xs[1::2]
        if width is not None:
            # Runs at either tile edge must be merged before checking their
            # width. Interior fragments are already complete.
            lo, hi = width
            lengths = end - left
            take = ((left == 0) | (end == SIZE) | ((lengths >= lo) & (lengths < hi)))
            y0, left, end = y0[take], left[take], end[take]
        for y, l, r in zip((y0+j*SIZE).tolist(), (left+i*SIZE).tolist(),
                           (end+i*SIZE-1).tolist()):
            row = rows.setdefault(y, [])
            if row and row[-1][1]+1 == l:
                row[-1] = row[-1][0], r
            else:
                row.append((l, r))
    return rows


def intervals(rows):
    return [(y, l, r) for y, entries in rows.items() for l, r in entries]


def prior_tiles(tiles, prior):
    """Only the fixed 3 m disk can provide missing support. Never mark it measured."""
    for tile in tiles.values():
        tile["support"] = tile["direct"].copy()
    if prior:
        for (i, j), (y, x) in prior.items():
            tile = tiles.get((i, j))
            if tile is not None:
                tile["support"][y, x] = ~tile["veto"][y, x]


def record_footprint(visited, cells):
    """Store actual pose evidence independently of the current sensor window."""
    for x, y in cells:
        address = x//SIZE, y//SIZE
        if address not in visited:
            visited[address] = np.zeros((SIZE, SIZE), dtype=bool)
        visited[address][y%SIZE, x%SIZE] = True


def update_undriven(tiles, visited):
    count = 0
    for address, tile in tiles.items():
        tile["undriven"] = (tile["direct"] & ~visited[address] if address in visited
                            else tile["direct"])
        count += np.count_nonzero(tile["undriven"])
    return int(count)


def apron(tiles, address, field, radius):
    """Copy a tile with its exact neighbor strips. Absent evidence stays false."""
    tx, ty = address
    side = SIZE + 2*radius
    result = np.zeros((side, side), dtype=bool)
    for i in (-1, 0, 1):
        for j in (-1, 0, 1):
            tile = tiles.get((tx+i, ty+j))
            if tile is None:
                continue
            x, y = i*SIZE+radius, j*SIZE+radius
            l, b = max(0, x), max(0, y)
            u, t = min(side, x+SIZE), min(side, y+SIZE)
            result[b:t, l:u] = tile[field][b-y:t-y, l-x:u-x]
    return result


class SupportBits:
    """A single layer's occupancy, packed on demand. No scores or decisions."""
    radius = 20
    stride = SIZE + 2*radius
    window = (1 << (stride*(2*radius+1))) - 1

    def __init__(self, tiles, field):
        self.tiles = tiles
        self.field = field
        self.packed = {}
        self.last = None

    def missing(self, x, y):
        # Consecutive headings at the same centre share only their bit window.
        x, y = index(x), index(y)
        if self.last != (x, y):
            address = x//SIZE, y//SIZE
            bits = self.packed.get(address)
            if bits is None:
                a = apron(self.tiles, address, self.field, self.radius)
                bits = int.from_bytes(np.packbits(~a, bitorder="little"), "little")
                self.packed[address] = bits
            self.value = (bits >> (x % SIZE + self.stride*(y % SIZE))) & self.window
            self.last = x, y
        return self.value
