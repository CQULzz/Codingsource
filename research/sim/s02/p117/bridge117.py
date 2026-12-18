"""P117/1. An externally admitted R2 worker only. No issuer or fallback."""
import fcntl
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import select
import stat
import sys
import time

W = Path('/mnt/data/lzz/Orin/workspace')
HERE = 'research/sim/s02/p117'
I = 'research/integration/s02'
Q = 'research/scheduler/s02/r2'
ROLES = ('arm0', 'arm1', 'judge')
P = 'research/sim/s02/p116'
PRODUCER = (P+'/pair116.py', 'fc8d49afcffe4b7f1b0b26aa13260bbd4e54592802d593341b887755ffef10e4')
RIG = ('research/sim/s02/p24/rig.json', 'fec8ed9b6ea299ed4f4ccf0f1f2f32b96d3b6563583f1d6917c9d5a5bb7a5a92')
ORIGINAL = {
    'p116': (P+'/DELIVERY.sha256', '59ef67ff893932e379f64ae92a845bd944bac05b19ebeb381975b77c14ef8cb6'),
    'i146': (I+'/i146/SEALED.sha256', '7e7e8f99e156f81e75127421dfc253bf277a083914ccce8d6109b2ebc48c9c9b'),
    'n125': ('research/navigation/s02/n125/CORE.sha256', '1d088a9bdcb23fc7f38feeb0b8f93b925f2485b90f0a080b2f2a7bf869b129a9'),
    'guards': (Q+'/GUARDS.sha256', '59175d4ce7920258e6032f8e94907e8f2887a6f2b2903a6078ee30650cf60438'),
    'light': (Q+'/q83/LIGHT.sha256', '67f64f3710779bea74d143e15b8c93b02afdb9d29e7d7ae01fd27789552ab885'),
}
_used = False


def _need(ok, field):
    if not ok:
        raise ValueError('P117/'+field)


def _sha(data):
    return sha256(data).hexdigest()


def _hex(v):
    return type(v) is str and re.fullmatch('[0-9a-f]{64}', v) is not None


def _fields(d, names):
    _need(type(d) is dict and set(d) == set(names.split()), 'schema')


def _json(x):
    return json.dumps(x, ensure_ascii=True, sort_keys=True, allow_nan=False,
                      separators=(',', ':')).encode('ascii')


def _read(rel, pin):
    # rel only comes from compiled constants, never from a peer or a manifest.
    path = W/rel
    _need(_hex(pin) and path.resolve(strict=True) == path and path.is_file(), 'file')
    data = path.read_bytes()
    _need(_sha(data) == pin, 'digest')
    return data


def _ports():
    ids, caps = [], []
    for fd, mode in ((3, os.O_RDONLY), (4, os.O_WRONLY)):
        st = os.fstat(fd)
        flags = fcntl.fcntl(fd, fcntl.F_GETFL)
        _need(stat.S_ISFIFO(st.st_mode) and
              (flags & os.O_ACCMODE) == mode, 'dedicated pipe')
        ids.append((st.st_dev, st.st_ino))
        caps.append(os.fpathconf(fd, 'PC_PIPE_BUF'))
    _need(ids[0] != ids[1] and min(caps) >= 1, 'distinct pipes')
    return tuple(ids), min(4096, *caps)


def _exchange(pulse, deadline, ports, send=None):
    # One atomic record per turn. No EOF dependency on passive R2 ancestors.
    pulse()
    _need(_ports() == ports, 'channel changed')
    cap = ports[1]
    left = (deadline - time.monotonic_ns())/1e9
    _need(left > 0, 'deadline')
    if send is None:
        _need(select.select([3], [], [], left)[0] == [3], 'input timeout')
        data = os.read(3, cap+1)
        _need(1 < len(data) <= cap and data.endswith(b'\n') and data.count(b'\n') == 1,
              'one input record')
    else:
        _need(1 < len(send) <= cap and send.endswith(b'\n') and send.count(b'\n') == 1,
              'one output record')
        _need(select.select([], [4], [], left)[1] == [4], 'output timeout')
        _need(os.write(4, send) == len(send), 'short output')
        data = None
    pulse()
    return data


def _order(frame, slot, ident):
    # The external party binds this exact envelope to the issued R2 job.
    # Matching its digest does not authenticate that party or give it authority.
    obj = json.loads(frame.decode('ascii'))
    _need(_json(obj)+b'\n' == frame, 'canonical envelope')
    _fields(obj, 'order order_sha role pid birth'+(' anchors' if slot == 2 else ''))
    pid, birth = obj['pid'], obj['birth']
    _need(type(pid) is type(birth) is int and pid > 1 and birth > 0
          and (pid, birth) == ident and obj['role'] == ROLES[slot], 'worker')
    order, pin = obj['order'], obj['order_sha']
    _fields(order, 'batch base jobs producer rig sources')
    _need(_hex(pin) and _sha(_json(order)) == pin and order['producer'] == list(PRODUCER)
          and order['rig'] == list(RIG), 'registered order')
    batch = order['batch']
    _need(type(batch) is str and re.fullmatch('[A-Z][A-Za-z0-9_-]{0,39}', batch), 'batch')
    src = order['sources']
    _fields(src, 'p117 p116 i146 n125 guards light')
    for key, (rel, expected) in ORIGINAL.items():
        _need(src[key] == expected, 'source set')
        _read(rel, expected)
    # P117 DELIVERY is locked AFTER its sources, BEFORE the independent order.
    rows = _read(HERE+'/DELIVERY.sha256', src['p117']).decode('ascii').splitlines()
    manifest = {}
    for row in rows:
        h, rel = row.split('  ', 1)
        _need(_hex(h) and rel not in manifest, 'manifest')
        manifest[rel] = h
    _read(HERE+'/bridge117.py', manifest[HERE+'/bridge117.py'])
    jobs = order['jobs']
    _need(type(jobs) is list and len(jobs) == 3, 'job count')
    for n, (role, job) in enumerate(zip(ROLES, jobs, strict=True), 1):
        rel = HERE+'/unit%02d.py'%n
        _need(type(job) is list and len(job) == 5 and type(job[2]) is int and job[2] >= 0
              and job == [role, batch+'.%02d'%n, job[2], rel, manifest[rel]], 'job order')
        _read(rel, manifest[rel])
    _need(os.sched_getaffinity(0) == {jobs[slot][2]}, 'core')
    name = order['base']
    _need(type(name) is str, 'base type')
    base = Path(name)
    _need(base.is_absolute() and str(base) == name and '..' not in base.parts
          and base.is_relative_to(W/I) and base != W/I
          and not base.is_relative_to(W/I/'i146'), 'parent scope')
    # I146.admit also enforces owner, directory mode and canonical real path.
    anchors = None
    if slot == 2:
        pins = obj['anchors']
        _need(type(pins) is list and len(pins) == 2 and all(map(_hex, pins))
              and pins[0] != pins[1], 'two custodian pins')
        anchors = tuple(pins)
    return base, pin, anchors


def _public(out):
    _need(type(out) is dict and out.get('status') in
          ('unresolved', 'not_triggered', 'root_stop_denied', 'observed_prefix'),
          'pair disposition')
    fields = 'denominator status exposure_ns dispositions prefix_counts'
    if out['status'] == 'observed_prefix':
        fields += (' first_slot first_open_interval_ns whole_price_ns new_direct'
                   ' withdrawn net_direct raw_new raw_common')
    _fields(out, fields)
    _need(out['denominator'] == (1, 2), 'denominator')
    return _json(out)+b'\n'


def enter(slot, B, L, A, C):
    global _used
    _need(not _used and type(slot) is int and 0 <= slot < 3, 'single use')
    _used = True
    main = sys.modules['__main__']
    _need(main.__file__ == str(W/HERE/('unit%02d.py'%(slot+1)))
          and callable(main.q83_check) and main.q83_cpu_s == 900
          and type(main.q83_deadline_ns) is int, 'R2 entry')
    pulse, deadline = main.q83_check, main.q83_deadline_ns
    pulse()
    _need(B is sys.modules['research.sim.s02.p116.pair116']
          and B.__file__ == str(W/PRODUCER[0]) and B.H.RIG_SHA == RIG[1]
          and L is sys.modules['literal146'] and A is sys.modules['archive146']
          and C is sys.modules['custody146'] and C.Codec is L.Codec
          and C.identity is A.identity and C.admit is A.admit
          and C.Writer is A.Writer and C.Reader is A.Reader
          and C.check is A.check is L.check and A.ROOT == W/I, 'module identities')
    ports = _ports()
    ident = A.identity()
    base, order_sha, anchors = _order(_exchange(pulse, deadline, ports), slot, ident)
    _need(A.admit(B, base, order_sha, PRODUCER[1], pulse) == base, 'admission')
    if slot < 2:
        # Do not enumerate the parent or touch the other arm.
        rig = _read(*RIG)
        pulse()
        index_pin = C.capture146(B, base=base, rank=slot, rig_bytes=rig,
                                 order_sha=order_sha, producer_sha=PRODUCER[1], pulse=pulse)
        _need(_hex(index_pin), 'index pin')
        wire = index_pin.encode('ascii')+b'\n'
    else:
        _need(set(os.listdir(base)) == {'arm0','arm1'}, 'judge root')
        summary = C.judge146(B, base=base, anchors=anchors, order_sha=order_sha,
                             producer_sha=PRODUCER[1], pulse=pulse)
        _need(set(os.listdir(base)) == {'arm0','arm1'}, 'judge root changed')
        wire = _public(summary)
    _need(A.identity() == ident and main.q83_check is pulse and
          main.q83_deadline_ns == deadline, 'worker drift')
    _exchange(pulse, deadline, ports, send=wire)
    ack = _exchange(pulse, deadline, ports)
    _need(ack == b'HELD '+_sha(wire).encode('ascii')+b'\n', 'custody not confirmed')
    pulse()
