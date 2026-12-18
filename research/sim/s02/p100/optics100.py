"""P100 numerical interface. No file, scene, clock, ROS, model or payment API.
The caller supplies the pinned P56/P57 modules, immutable calibration bytes and
one immutable packet. first_batch is a numerical argument, not a trust source.
"""
import math
import struct
from hashlib import sha256
from typing import NamedTuple


class Packet100(NamedTuple):
    index: int
    start: tuple             # (x,y,yaw) in map, binary64
    gear: int
    parts: tuple             # tuple of (until_ns,ds,da) before wire accumulation
    effective: tuple         # sole wire realization, same layout
    rig_id: str
    rig_config_sha256: str
    table_sha256: str        # digest of the original <II6d rows, not the rig JSON


class Numeric100(NamedTuple):
    basis_sha256: str        # input correlation only
    end: tuple               # numerical end, never an entity reading
    end_gear: int
    slots: bytes             # all slots: <IIBd (id,offset,0/1/2,first_m)
    hits: bytes              # ordered subset: <3fII3fd
    counts: tuple            # (explicit miss, near occlusion, retained hit)


_N = 48845
_T = 100000000
_BATCH = 1024
_SLOT = struct.Struct("<IIBd")


def _need(ok, label):
    if not ok:
        raise ValueError(label)


def _legs(x):
    _need(type(x) is tuple and 1 <= len(x) <= 256, "packet size")
    raw = bytearray()
    for step in x:
        _need(type(step) is tuple and len(step) == 3 and type(step[0]) is int
              and 0 < step[0] <= _T and all(type(v) is float and math.isfinite(v)
              for v in step[1:]), "noncanonical increment")
        raw.extend(struct.pack("<qdd", *step))
    return bytes(raw)


def _pose(p):
    _need(type(p) is tuple and len(p) == 3 and
          all(type(x) is float and math.isfinite(x) for x in p), "map pose")
    return struct.pack("<3d", *p)


def _prepare(port56, rolling57, packet, table):
    p = packet
    _need(type(p) is Packet100 and type(p.index) is int and 0 <= p.index <= 2
          and type(p.gear) is int and p.gear in (-1, 0, 1), "three-packet boundary")
    _need(port56.T == rolling57.T == _T and port56.Z == rolling57.Z,
          "inconsistent clock or Z")
    _need(type(table) is bytes and len(table) == _N * 56 and
          all(type(v) is str for v in (p.rig_id, p.rig_config_sha256, p.table_sha256))
          and p.rig_id == port56.RIG and p.rig_config_sha256 == port56.RIG_CONFIG
          and sha256(table).hexdigest() == p.table_sha256, "calibration binding")
    start_bits = _pose(p.start)
    raw, eff = _legs(p.parts), _legs(p.effective)
    # Never pass effective increments through a second accumulator.
    _need(_legs(port56.wire_parts(p.parts)) == eff, "wire realization")
    if p.index == 0:
        _need(p.start == (0., 0., 0.) and p.gear == 0 and p.parts == port56.REST,
              "initial REST only")
    else:
        _need(any(d or a for _, d, a in p.effective), "idle substitute")
    end, gear = port56._end(p.start, p.gear, p.effective)
    _pose(end)
    basis = sha256(b"P100/1\x00" + bytes.fromhex(p.rig_id + p.rig_config_sha256 +
                  p.table_sha256) + struct.pack("<BbdH", p.index, p.gear, port56.Z,
                  len(p.parts)) + start_bits + raw + eff).hexdigest()
    rays = rolling57.table(table)
    _need(len(rays) == _N, "incomplete calibrated rows")
    return basis, end, gear, rolling57.cuts(p.start, p.effective), rays


def _world(pose, row, z):
    x, y, h = pose
    ox, oy, oz, dx, dy, dz = row
    c, s = math.cos(h), math.sin(h)
    origin = (c*ox - s*oy + x, s*ox + c*oy + y, oz + z)
    vx, vy = c*dx - s*dy, s*dx + c*dy
    norm = math.sqrt(vx*vx + vy*vy + dz*dz)
    _need(math.isfinite(norm) and norm > 0. and all(map(math.isfinite, origin)),
          "invalid world ray")
    unit = (vx/norm, vy/norm, dz/norm)
    _need(all(map(math.isfinite, unit)), "invalid cast direction")
    return origin, unit


def _response(answer, query):
    _need(type(answer) is tuple and len(answer) == 5 and
          all(type(v) is int for v in answer[:3]) and answer[:3] == query[:3],
          "missing, foreign or reordered slot")
    tag, d = answer[3:]
    _need(type(tag) is str, "untyped answer")
    if tag == "miss":
        _need(d is None, "miss with range")
        return 0, 0.
    _need(tag == "first" and type(d) is float and math.isfinite(d)
          and 0. <= d <= 15., "unknown or invalid first intersection")
    return (1 if d < .2 else 2), d


def project100(port56, rolling57, packet, table, first_batch):
    """Compute one numerical packet. No implicit retry, source or observed state.
    first_batch(queries, 0., 15.) returns one tuple of replies in input order.
    A query is (beam_id, off_ns, abs_ns, origin_xyz, unit_xyz).
    A reply is (beam_id, off_ns, abs_ns, 'first'|'miss', distance_m|None).
    """
    _need(callable(first_batch), "missing geometry function")
    basis, end, gear, plan, rays = _prepare(port56, rolling57, packet, table)
    data, log, counts = bytearray(), bytearray(), [0, 0, 0]
    keys = tuple(rays)
    for first in range(0, _N, _BATCH):
        queries, poses = [], []
        for b in keys[first:first+_BATCH]:
            t, row = rays[b]
            pose = rolling57.where(plan, t)
            origin, unit = _world(pose, row, port56.Z)
            queries.append((b, t, packet.index * _T + t, origin, unit))
            poses.append(pose)
        answers = first_batch(tuple(queries), 0., 15.)
        _need(type(answers) is tuple and len(answers) == len(queries), "batch cardinality")
        for q, pos, answer in zip(queries, poses, answers, strict=True):
            kind, d = _response(answer, q)
            b, t = q[:2]
            log.extend(_SLOT.pack(b, t, kind, d))
            counts[kind] += 1
            if kind == 2:
                # P57 uses the UNnormalized rotated row to reconstruct the hit.
                op = rolling57.transform(pos, rays[b][1], d)
                _need(all(map(math.isfinite, struct.unpack("<6f", op))), "nonfinite hit")
                data.extend(op[12:] + struct.pack("<II", b, t) + op[:12] + struct.pack("<d", d))
    _need(len(log) == _N * _SLOT.size and sum(counts) == _N
          and len(data) == 40 * counts[2], "partial packet")
    return Numeric100(basis, end, gear, bytes(log), bytes(data), tuple(counts))


def reconcile100(port56, rolling57, seam99, packet, table, result):
    """Read-only structural comparison. Returns only counts, never source validation.
    No geometry call. A consistent omission in both the slots and the hits
    cannot be detected without an independent source of the first distances.
    """
    basis, end, gear, plan, rays = _prepare(port56, rolling57, packet, table)
    _need(type(result) is Numeric100 and type(result.basis_sha256) is str
          and result.basis_sha256 == basis and _pose(result.end) == _pose(end)
          and type(result.end_gear) is int and result.end_gear == gear, "wrong numerical input")
    ledger, hits = result.slots, result.hits
    _need(type(ledger) is bytes and len(ledger) == _N * _SLOT.size
          and type(hits) is bytes and len(hits) <= _N * 40 and len(hits) % 40 == 0,
          "invalid record length")
    counts, cursor = [0, 0, 0], 0
    for (b, (t, row)), (k, u, kind, d) in zip(
            rays.items(), _SLOT.iter_unpack(ledger), strict=True):
        _need((k, u) == (b, t) and kind in (0, 1, 2), "slot order or status")
        if kind == 0:
            _need(struct.pack("<d", d) == bytes(8), "noncanonical miss")
        else:
            _need(math.isfinite(d) and 0. <= d <= 15. and (d < .2) == (kind == 1),
                  "incorrect near or far classification")
        hit = None
        if kind == 2:
            hit = hits[cursor:cursor+40]
            _need(len(hit) == 40, "deleted hit")
            cursor += 40
        seam99.compare_slot99(rolling57, plan, slot=(b, t, row),
            disposition="miss" if kind == 0 else "first",
            first_m=None if kind == 0 else d, hit=hit)
        counts[kind] += 1
    _need(cursor == len(hits) and type(result.counts) is tuple
          and all(type(n) is int for n in result.counts)
          and tuple(counts) == result.counts, "extra hit or inconsistent totals")
    return tuple(counts)
