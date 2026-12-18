"""Finite analytic model only. No packet from O3, rig loader or previous hit input."""
import math
import struct
from hashlib import sha256
from typing import NamedTuple
from .geometry101 import T, Scene101, boxes101, clipper101, faces101, need

N = 48845
ROOT = (0., 0., 0., 0)
SLOT = struct.Struct("<IIBd")
OBJECTS = struct.Struct("<Q")


class Model101(NamedTuple):
    arm: str
    horizon: int             # cap, INCLUDING the initial stationary packet
    scene: Scene101
    rig_id: str
    rig_config_sha256: str
    table_sha256: str


class Motion101(NamedTuple):
    arm: str
    index: int
    begin_ns: int
    end_ns: int              # absolute model time
    parent: str
    start: tuple             # (x,y,yaw,gear)
    parts: tuple             # cumulative times, incremental ds,da
    effective: tuple
    cut: tuple               # actual numerical packet end, never a chart vertex
    pad_ns: int


class Cursor101(NamedTuple):
    domain: str
    next_index: int
    at_ns: int
    cut: tuple
    chain: str


class Numeric101(NamedTuple):
    basis: str
    slots: bytes             # 17 bytes per slot, P100 order
    objects: bytes           # verifier-only mask, one uint64 per slot
    hits: bytes              # retained 40-byte rows, no material or permission
    counts: tuple


def _hex(s):
    need(type(s) is str and len(s) == 64 and
         all(c in "0123456789abcdef" for c in s), "canonical SHA256 required")
    return bytes.fromhex(s)


def _state(p):
    need(type(p) is tuple and len(p) == 4 and type(p[3]) is int and p[3] in (-1, 0, 1)
         and all(type(v) is float and math.isfinite(v) for v in p[:3]), "pose or gear")
    return struct.pack("<3db", *p)


def begin101(model):
    need(type(model) is Model101 and type(model.horizon) is int
         and 1 <= model.horizon <= 49, "finite model cap")
    arm = model.arm
    need(type(arm) is str and 1 <= len(arm) <= 128 and
         all(33 <= ord(c) <= 126 for c in arm), "explicit arm required")
    rows = boxes101(model.scene)
    h = sha256(b"P101/1-model\0" + struct.pack("<BBB", len(arm), model.horizon,
               len(rows)) + arm.encode("ascii"))
    for s in (model.rig_id, model.rig_config_sha256, model.table_sha256):
        h.update(_hex(s))
    for row in rows:
        h.update(struct.pack("<6d", *row))
    root = sha256(b"P101/1-rest\0" + h.digest() + _state(ROOT)).hexdigest()
    return Cursor101(h.hexdigest(), 0, 0, ROOT, root)


def _join(model, previous, motion, wire, rolling, optics):
    initial = begin101(model)
    c, m = previous, motion
    need(type(c) is Cursor101 and type(m) is Motion101, "model-only packet types")
    need(type(c.domain) is str and c.domain == initial.domain
         and type(m.arm) is str and m.arm == model.arm, "different model or arm")
    need(type(c.next_index) is type(m.index) is int
         and 0 <= m.index == c.next_index < model.horizon, "sequence or horizon")
    need(type(c.at_ns) is type(m.begin_ns) is type(m.end_ns) is int
         and c.at_ns == m.begin_ns == m.index*T and m.end_ns == m.begin_ns + T,
         "noncontiguous model clock")
    need(_hex(c.chain) == _hex(m.parent) and _state(c.cut) == _state(m.start),
         "previous digest or numerical seam")
    need(type(m.pad_ns) is int and m.pad_ns == 0, "unmodelled padding")
    need(wire.T == rolling.T == T and wire.Z == rolling.Z == -.005843221999999981
         and model.rig_id == wire.RIG and model.rig_config_sha256 == wire.RIG_CONFIG,
         "clock, mount or nominal rig mismatch")
    raw, eff = optics._legs(m.parts), optics._legs(m.effective)
    need(optics._legs(wire.wire_parts(m.parts)) == eff, "wire realization changed")
    if m.index == 0:
        need(c.chain == initial.chain and _state(m.start) == _state(ROOT)
             and raw == optics._legs(((T, 0., 0.),)), "initial rest only")
    else:
        need(c.chain != initial.chain and any(d or a for _, d, a in m.effective),
             "root reuse or substitute wait")
    end, gear = wire._end(m.start[:3], m.start[3], m.effective)
    need(_state(m.cut) == _state((*end, gear)), "different cut pose or gear")
    head = struct.pack("<BqqH", m.index, m.begin_ns, m.end_ns, len(m.parts))
    return sha256(b"P101/1-motion\0" + _hex(c.domain) + _hex(c.chain) + head
                  + _state(m.start) + raw + eff + _state(m.cut)).hexdigest()


def _fold(model, previous, motion, table, wire, rolling, optics, record, audit):
    # Check BOTH numerical endpoints and the actual wire realization before a cast.
    basis = _join(model, previous, motion, wire, rolling, optics)
    need(type(table) is bytes and len(table) == N*56
         and sha256(table).hexdigest() == model.table_sha256, "different calibration")
    plan = rolling.cuts(motion.start[:3], motion.effective)
    rays = rolling.table(table)
    need(len(rays) == N, "short table")
    if audit:
        need(type(record) is Numeric101 and type(record.basis) is str
             and record.basis == basis, "foreign packet")
        slots, objects, hits = record.slots, record.objects, record.hits
        need(type(slots) is type(objects) is type(hits) is bytes
             and len(slots) == N*SLOT.size and len(objects) == N*OBJECTS.size
             and 0 <= len(hits) <= N*40 and len(hits) % 40 == 0, "record sizes")
        need(type(record.counts) is tuple and len(record.counts) == 3
             and all(type(k) is int and k >= 0 for k in record.counts), "count types")
        first = faces101(model.scene)
    else:
        slots, objects, hits = bytearray(), bytearray(), bytearray()
        first = clipper101(model.scene)
    counts = [0, 0, 0]
    cursor = 0
    for j, (b, (t, row)) in enumerate(rays.items()):
        pose = rolling.where(plan, t)
        o, v = optics._world(pose, row, wire.Z)
        d, mask = first(o, v)
        kind = 0 if d is None else (1 if d < .2 else 2)
        sb = SLOT.pack(b, t, kind, 0. if d is None else d)
        mb = OBJECTS.pack(mask)
        if audit:
            if (slots[j*SLOT.size:(j+1)*SLOT.size] != sb or
                    objects[j*OBJECTS.size:(j+1)*OBJECTS.size] != mb):
                raise ValueError(("first contact", motion.index, b, motion.begin_ns+t))
        else:
            slots.extend(sb)
            objects.extend(mb)
        counts[kind] += 1
        if kind == 2:
            op = rolling.transform(pose, row, d)
            need(all(map(math.isfinite, struct.unpack("<6f", op))), "nonfinite row")
            hb = op[12:] + struct.pack("<II", b, t) + op[:12] + struct.pack("<d", d)
            if audit:
                if hits[cursor:cursor+40] != hb:
                    raise ValueError(("hit order or bytes", motion.index, b, motion.begin_ns+t))
            else:
                hits.extend(hb)
            cursor += 40
    need(cursor == len(hits) and sum(counts) == N, "surplus hit or incomplete slots")
    if audit:
        need(tuple(counts) == record.counts, "wrong slot counts")
    else:
        record = Numeric101(basis, bytes(slots), bytes(objects), bytes(hits), tuple(counts))
    chain = sha256(b"P101/1-step\0" + _hex(basis))
    for data in (record.slots, record.objects, record.hits, struct.pack("<3I", *counts)):
        chain.update(data)
    return Cursor101(previous.domain, motion.index+1, motion.end_ns,
                     motion.cut, chain.hexdigest()), record


def advance101(model, previous, motion, table, *, wire, rolling, optics):
    """One new packet. There is deliberately no observed-bytes argument."""
    return _fold(model, previous, motion, table, wire, rolling, optics, None, False)


def audit101(model, previous, motion, table, record, *, wire, rolling, optics):
    """Use the reviewer's OWN prior cursor, original motion and calibration."""
    return _fold(model, previous, motion, table, wire, rolling, optics, record, True)[0]
