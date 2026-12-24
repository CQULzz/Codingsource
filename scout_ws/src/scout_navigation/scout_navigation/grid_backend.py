"""Use native grid helpers when built. The original CPU path remains selectable."""
from functools import lru_cache
import importlib
import os

import numpy as np

from . import storage

mode = os.environ.get("SCOUT_GRID_BACKEND", "auto")
if mode not in ("auto", "native", "python"):
    raise ValueError("SCOUT_GRID_BACKEND must be auto, native or python")
ops = None
if mode != "python":
    try:
        ops = importlib.import_module("._grid_ops", __package__)
    except ModuleNotFoundError as exc:
        if mode == "native" or exc.name != __package__ + "._grid_ops":
            raise
    if ops is not None and not all(hasattr(ops, name) for name in
                                   ('rank_tile', 'flanked', 'stop_checks', 'merge_low',
                                    'usable_heads', 'passages', 'support_counts')):
        if mode == "native":
            raise ImportError("outdated Scout grid extension, rebuild scout_navigation")
        ops = None


# Copy these padded map values once per refresh. The 32-cell border is
# sufficient for a flanked run shorter than 32 and for every stop footprint.
_HALO = 32
_HEADINGS = tuple(range(16))


@lru_cache(maxsize=3)
def _encode(group):
    from .terrain import _spans, template
    data = bytearray([len(group)])
    for h in group:
        if template(h, 'S')[1]:
            raise ValueError('a stop with direction gates needs a regular layer check')
        spans = _spans(h, 'S')
        data.append(len(spans))
        for j, a, b in spans:
            if max(abs(j), abs(a), abs(b)) > 16:
                raise ValueError('stop exceeds cache guard')
            data.extend((j+_HALO, a+_HALO, b+_HALO))
    return bytes(data)


@lru_cache(maxsize=3)
def _motions(group):
    """Encode immutable geometry only, in Layer._check and Layer.gates order."""
    from .terrain import _spans, template
    from .lattice import OFF

    def motion(h, c):
        spans, readers = _spans(h, c), template(h, c)[1]
        if not spans or not readers:
            raise ValueError('motion must include support and direction checks')
        data = bytearray([len(spans)])
        for j, a, b in spans:
            if max(abs(j), abs(a), abs(b)) > _HALO:
                raise ValueError('motion exceeds padded tile')
            data.extend((j+_HALO, a+_HALO, b+_HALO))
        for dx, dy, k, z in readers:
            ox, oy = OFF[k]
            if max(abs(dx), abs(dy), abs(ox), abs(oy)) > _HALO:
                raise ValueError('direction reader exceeds padded tile')
            data.extend((dx+_HALO, dy+_HALO, k, z, ox+_HALO, oy+_HALO))
        return bytes(data)

    moves = 'FR+-' if group == _HEADINGS else 'FR'
    return tuple((h, tuple((c, motion(h, c)) for c in moves)) for h in group)


def prepare_geometry():
    """Build only static footprint spans and gate offsets before handling scans."""
    if ops is not None:
        for group in (_HEADINGS, (0, 8), (4, 12)):
            _encode(group)
            _motions(group)


def _score_views(m):
    """Current shallow views only. Unusual layers keep their Python readers."""
    scores = getattr(m, 'scores', None)
    if (type(scores) is not storage.Values or scores.tiles is not m.tiles
            or scores.field != 'scored' or 'get' in vars(scores)
            or type(getattr(m, 'low', None)) is not dict or type(m.prior) is not frozenset
            or type(getattr(m, 'risk_keys', None)) is not set
            or type(getattr(m, 'pending', None)) is not set):
        return None
    views = {}
    for address, tile in m.tiles.items():
        valid, values = tile.get('scored'), tile.get('scores')
        if (type(valid) is not np.ndarray or valid.shape != (128, 128)
                or valid.dtype != np.bool_ or not valid.flags.c_contiguous
                or type(values) is not np.ndarray or values.shape != (128, 128, 8)
                or values.dtype != np.float32 or not values.flags.c_contiguous):
            return None
        views[address] = valid, values
    return views


def batch_for(layer, previous=None):
    """Accelerate only the default unmetered layer with native tile views."""
    if ops is None:
        return None
    from .terrain import Layer
    if (storage.SIZE != 128 or type(layer) is not Layer or layer is not layer.m.layer
            or hasattr(layer, 'charge') or type(layer.cache) is not dict
            or any(name in vars(layer) for name in ('ok', 'check', '_check', 'gates'))):
        return None
    m = layer.m
    bits = layer.bits
    if (type(bits) is not storage.SupportBits or bits.tiles is not m.tiles
            or bits.field != ('support' if m.prior else 'direct') or 'missing' in vars(bits)):
        return None
    for view, field in ((m.direct, 'direct'), (m.veto, 'veto'),
                        (layer.support, 'support' if m.prior else 'direct')):
        if type(view) is not storage.Cells or view.tiles is not m.tiles or view.field != field:
            return None
    if (type(m.tiles) is not dict or any(type(tile) is not dict for tile in m.tiles.values())
            or any(max(abs(i), abs(j)) >= 2**32 for i, j in m.tiles)):
        return None
    return _Checks(layer, previous or {})


def support_counts(m, cells):
    """Match the scalar set calculation only on the ordinary current map."""
    if (ops is None or storage.SIZE != 128 or type(cells) is not set
            or type(m.prior) is not frozenset or type(m.expired) is not set):
        return None
    for field in ('direct', 'hard', 'veto'):
        view = getattr(m, field)
        if type(view) is not storage.Cells or view.tiles is not m.tiles or view.field != field:
            return None
    entries = []
    for address, tile in m.tiles.items():
        if any(type(v) is not int or abs(v) >= 2**32 for v in address):
            return None
        planes = tile['direct'], tile['hard'], tile['veto']
        if any(type(a) is not np.ndarray or a.dtype != np.bool_ or not a.flags.c_contiguous
               or a.shape != (128, 128) for a in planes):
            return None
        entries.append((address, *planes))
    return ops.support_counts(tuple(entries), cells, m.prior, m.expired)


class _Tile:
    """Default extraction only. Hold a single exact, padded generation."""
    def __init__(self, signature):
        self.signature = signature
        self.denied = {}
        self.runs = {}
        self.ranked = None

    def retain_denials(self, old):
        # One bit per cell, 16 bits per horizontal chunk. Test every bit of
        # every plane in each 16x16 block and its eight neighbors. This is
        # sufficient for all of the encoded stop spans, including at seams.
        if len(old.denied) < 16 or len(old.signature) != len(self.signature):
            # Sparse tiles are cheaper to check directly.
            return

        def words(signature):
            return np.frombuffer(signature, np.uint16).reshape(-1, 12, 16, 12)
        changed = (words(self.signature) != words(old.signature)).any(axis=(0, 2))
        rows = changed[:-2] | changed[1:-1] | changed[2:]
        dirty = (rows[:, :-2] | rows[:, 1:-1] | rows[:, 2:])[1:-1, 1:-1].tolist()
        for key, value in old.denied.items():
            x, y = key[0]
            if not dirty[(y//16) % 8][(x//16) % 8]:
                self.denied[key] = value


class _Checks:
    """Reuse only geometry after comparing every support and veto bit.

    Never reuse a successful stop, a translation, a turn or a score. A cached
    failure contains the same first missing cell and its current veto class.
    """
    def __init__(self, layer, previous):
        self.layer = layer
        self.planes = {}
        self.tiles = {}
        self.views = _score_views(layer.m)
        self.neighbors = {}
        for address, tile in layer.m.tiles.items():
            if not tile['direct'].any():
                continue
            direct = storage.apron(layer.m.tiles, address, 'direct', _HALO)
            veto = storage.apron(layer.m.tiles, address, 'veto', _HALO)
            support = (storage.apron(layer.m.tiles, address, 'support', _HALO)
                       if layer.m.prior else direct)
            self.planes[address] = direct, veto, support
            arrays = (direct, veto, support) if layer.m.prior else (direct, veto)
            signature = b''.join(np.packbits(a).tobytes() for a in arrays)
            old = previous.get(address)
            if old is not None and old.signature == signature:
                self.tiles[address] = old
            else:
                current = _Tile(signature)
                if old is not None:
                    current.retain_denials(old)
                self.tiles[address] = current

    def rank(self, address):
        self.layer.current()
        tile = self.tiles[address]
        if tile.ranked is None:
            direct = self.planes[address][0]
            tile.ranked = ops.rank_tile(direct[16:-16, 16:-16].copy(), *address)
        return tile.ranked

    def passages(self, vertical, width, radius, group):
        self.layer.current()
        key = not vertical, width, 2*radius
        entries = []
        for address, tile in self.tiles.items():
            direct, veto, _ = self.planes[address]
            if key not in tile.runs:
                tile.runs[key] = ops.flanked(direct, veto, *address, *key)
            entries.append((address, tile.runs[key], direct, tile.denied))
        return ops.passages(tuple(entries), vertical, radius, group, self.layer.cache, self.heads)

    def heads(self, xy, group=_HEADINGS):
        layer = self.layer
        layer.current()
        x, y = xy
        address = x//128, y//128
        tile = self.tiles[address]
        key = xy, group
        unavailable = tile.denied.get(key)
        if unavailable is not None:
            layer.cache.update(unavailable)
            return ()
        _, veto, support = self.planes[address]
        failures = ops.stop_checks(support, veto, x, y, _encode(group))
        if all(failures):
            unavailable = {(x, y, h, 'S'): v for h, v in zip(group, failures)}
            tile.denied[key] = unavailable
            layer.cache.update(unavailable)
            return ()
        m = layer.m
        if self.views is not None and not m.risk_keys and not m.pending:
            if address not in self.neighbors:
                i, j = address
                self.neighbors[address] = tuple(self.views.get((i+dx, j+dy))
                                                for dy in (-1, 0, 1) for dx in (-1, 0, 1))
            return ops.usable_heads(support, veto, x, y, self.neighbors[address],
                                    m.low, m.prior, layer.cache, failures, _motions(group))
        moves = 'FR+-' if group == _HEADINGS else 'FR'
        heads = []
        for h, failure in zip(group, failures):
            result = layer.cache.setdefault((x, y, h, 'S'), failure or ('ok', None, 1.))
            if result[0] == 'ok' and any(layer.ok((x, y, h), c) for c in moves):
                heads.append(h)
        return tuple(heads)
