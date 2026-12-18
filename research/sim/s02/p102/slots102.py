"""P102 analytic geometry only. The same original inputs are required on both sides."""
from hashlib import sha256
import math
import struct
from typing import NamedTuple

from ..p101.geometry101 import clipper101, faces101, need
from ..p101.seam101 import N, T, SLOT, OBJECTS
from .join102 import Cursor102, Join102, join102, same


class Numeric102(NamedTuple):
    joined: Join102
    slots: bytes                 # <IIBd : all original IDs and offsets
    objects: bytes               # <Q : private object ties, including near occlusion
    hits: bytes                  # <3fII3fd : strictly retained subsequence
    counts: tuple                # misses, near, retained
    tail_counts: tuple           # subset whose offsets are in the appended wait


def pose102(rolling, joined, offset_ns):
    """A diagnostic on an already checked join, not a motion or permission source."""
    need(type(joined) is Join102 and type(offset_ns) is int and 0 <= offset_ns < T,
         'offset outside packet')
    plan = rolling.cuts(joined.start[:3], joined.effective)
    pos = rolling.where(plan, offset_ns)
    # At an exact cut P57 uses the preceding piece's endpoint. No double counting.
    return pos, bool(joined.pad_ns and offset_ns > T-joined.pad_ns)


def _run(model, c, frame, table, *, C, wire, rolling, optics,
         page, book, offer, review, record):
    joined = join102(model, c, frame, wire=wire, C=C, page=page, book=book, offer=offer)
    need(rolling.T == wire.T == T and rolling.Z == wire.Z == -.005843221999999981
         and model.rig_id == wire.RIG and model.rig_config_sha256 == wire.RIG_CONFIG
         and type(table) is bytes and len(table) == N*56
         and sha256(table).hexdigest() == model.table_sha256, 'table, rig or base height')
    if review:
        need(type(record) is Numeric102 and type(record.joined) is Join102
             and same(tuple(record.joined), tuple(joined)), 'wrong packet binding')
        need(type(record.slots) is type(record.objects) is type(record.hits) is bytes
             and len(record.slots) == N*SLOT.size and len(record.objects) == N*OBJECTS.size
             and len(record.hits) % 40 == 0 and len(record.hits) <= 40*N, 'record lengths')
    rays = rolling.table(table)
    need(len(rays) == N, 'incomplete table')
    plan = rolling.cuts(joined.start[:3], joined.effective)
    first = faces101(model.scene) if review else clipper101(model.scene)
    slots, masks, hits = bytearray(), bytearray(), bytearray()
    counts, tail, consumed = [0, 0, 0], [0, 0, 0], 0
    for k, (beam, (t, row)) in enumerate(rays.items()):
        pos = rolling.where(plan, t)
        waiting = t > T-joined.pad_ns
        if waiting:
            need(same(pos, joined.cut[:3]), 'movement during terminal rest')
        d, mask = first(*optics._world(pos, row, wire.Z))
        status = 0 if d is None else 1 if d < .2 else 2
        counts[status] += 1
        if waiting:
            tail[status] += 1
        slot = SLOT.pack(beam, t, status, 0. if d is None else d)
        obj = OBJECTS.pack(mask)
        if review:
            if (slot != record.slots[k*SLOT.size:(k+1)*SLOT.size] or
                    obj != record.objects[k*OBJECTS.size:(k+1)*OBJECTS.size]):
                raise ValueError(('slot', frame.index, beam, frame.begin_ns+t))
        else:
            slots.extend(slot)
            masks.extend(obj)
        if status == 2:
            op = rolling.transform(pos, row, d)
            need(all(map(math.isfinite, struct.unpack('<6f', op))), 'float32 overflow')
            hit = op[12:] + struct.pack('<II', beam, t) + op[:12] + struct.pack('<d', d)
            if review:
                if hit != record.hits[consumed:consumed+40]:
                    raise ValueError(('ordered return', frame.index, beam, frame.begin_ns+t))
            else:
                hits.extend(hit)
            consumed += 40
    need(sum(counts) == N, 'slot count')
    if review:
        need(consumed == len(record.hits)
             and same((tuple(counts), tuple(tail)), (record.counts, record.tail_counts)),
             'extra row, count or terminal rest mismatch')
    else:
        record = Numeric102(joined, bytes(slots), bytes(masks), bytes(hits),
                            tuple(counts), tuple(tail))
    h = sha256(b'P102/1-step\0' + bytes.fromhex(joined.basis))
    for part in (record.slots, record.objects, record.hits, struct.pack('<6I', *counts, *tail)):
        h.update(part)
    versions = c.versions if joined.version is None else c.versions + (joined.version,)
    nxt = Cursor102(c.domain, c.count+1, joined.cut, versions, joined.carry, h.hexdigest())
    return nxt, record


def advance102(model, c, frame, table, *, C, wire, rolling, optics,
               page=None, book=None, offer=None):
    return _run(model, c, frame, table, C=C, wire=wire, rolling=rolling, optics=optics,
                page=page, book=book, offer=offer, review=False, record=None)


def audit102(model, c, frame, table, record, *, C, wire, rolling, optics,
             page=None, book=None, offer=None):
    """Independent prior cursor and retained selection required. No claimed pose drives a ray."""
    return _run(model, c, frame, table, C=C, wire=wire, rolling=rolling, optics=optics,
                page=page, book=book, offer=offer, review=True, record=record)[0]
