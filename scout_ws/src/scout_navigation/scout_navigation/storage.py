"""Sparse, world-registered tile storage. No interpolation or score aggregation."""
from collections.abc import Set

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


def runs(tiles, field, transpose=False):
    """Convert contiguous tile runs to inclusive world intervals and merge seams."""
    rows = {}
    for (i, j), tile in sorted(tiles.items()):
        a = tile[field]
        if transpose:
            a, i, j = a.T, j, i
        diff = np.diff(a.astype(np.int8), axis=1, prepend=np.int8(0), append=np.int8(0))
        ys, xs = np.nonzero(diff)
        for y, l, r in zip((ys[::2]+j*SIZE).tolist(), (xs[::2]+i*SIZE).tolist(),
                           (xs[1::2]+i*SIZE-1).tolist()):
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
