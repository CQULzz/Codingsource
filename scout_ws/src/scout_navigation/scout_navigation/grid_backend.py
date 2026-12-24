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
    for view, field in ((m.direct, 'direct'), (m.veto, 'veto'),
                        (layer.support, 'support' if m.prior else 'direct')):
        if type(view) is not storage.Cells or view.tiles is not m.tiles or view.field != field:
            return None
    if any(max(abs(i), abs(j)) >= 2**32 for i, j in m.tiles):
        return None
    return _Checks(layer, previous or {})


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

    def flanked(self, transpose, lo, hi):
        self.layer.current()
        key = transpose, lo, hi
        for address, tile in self.tiles.items():
            if key not in tile.runs:
                direct, veto, _ = self.planes[address]
                tile.runs[key] = ops.flanked(direct, veto, *address, *key)
            yield from tile.runs[key]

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
        moves = 'FR+-' if group == _HEADINGS else 'FR'
        heads = []
        for h, failure in zip(group, failures):
            result = layer.cache.setdefault((x, y, h, 'S'), failure or ('ok', None, 1.))
            if result[0] == 'ok' and any(layer.ok((x, y, h), c) for c in moves):
                heads.append(h)
        return tuple(heads)
