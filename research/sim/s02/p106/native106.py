"""Indoor D, one active P56 return at a time. No launcher, device selection,
model, grant, sensor, policy, map implementation or receipt issuer here.
Only a separately admitted owner may bind evidence, push_map and live objects.
"""
from hashlib import sha256
from struct import Struct
from time import monotonic_ns
from typing import NamedTuple

from research.sim.s02.p56 import port56 as W
from research.sim.s02.p57 import rolling57
from research.sim.s02.p69.r3.physical69 import (
    LIMIT, PROFILE as OLD_PROFILE, ROOT, initial, pin, name, chain, same, fields,
    physical_delta, require,
)

FAMILY = 'P106/1.indoor.map40'
MAPPER = 'elevation_mapping_cupy_2204'
FORMAT = 'map/xyz-f32/id-u32/off-u32/origin-f32/range-f64/le40'


def _table106(rays):
    """Recover P57.table's exact little-endian representation in insertion order."""
    require(type(rays) is dict and len(rays) == 48845, 'optical table size')
    h, fmt = sha256(), Struct('<II6d')
    last_id = last_t = -1
    for beam, (t, row) in rays.items():
        require(type(beam) is type(t) is int and last_id < beam < 57600
                and last_t < t < W.T, 'optical table order')
        h.update(fmt.pack(beam,t,*row))
        last_id, last_t = beam,t
    return h.hexdigest()


class Scope106(NamedTuple):
    arm: str
    run: str
    session: str
    startup: str
    table: str
    mapper_sources: str
    ht_sources_and_weights: str
    config: str
    generation: str                  # isolated mapper lifetime, not a clock
    pristine: str                    # independent initial state anchor
    wall_ns: int                     # absolute CLOCK_MONOTONIC deadline


class Paid106(NamedTuple):
    source: str                      # digest of THIS original intake
    previous_version: object         # None exactly at first scan
    payment_ref: str                 # independent physical record
    returned_ns: int                 # private 'sent'.done_ns
    lower_ns: int                    # separately established b <= min(U, A)
    earlier_ns: int                  # other continuing upper limits including W


class MapInput106(NamedTuple):
    generation: str
    index: int
    begin_ns: int
    end_ns: int
    start_pose: tuple
    end_pose: tuple                  # measured odometry, not a transform for the hits
    entity_pose: tuple
    body_z: float
    start_gear: int
    gear: int
    effective: tuple
    previous_version: object
    previous_state: str
    source: str
    format: str
    count: int
    cloud_sha: str
    rows: bytes


class Applied106(NamedTuple):
    source: str
    generation: str
    index: int
    count: int
    nbytes: int
    cloud_sha: str
    parent: object
    before: str
    state: str                       # same content allowed on a no-change update
    version: str                     # fresh occurrence, even on a no-change update
    layers: str                      # independently held grid + masks + world chart
    kernel_ref: str
    begin_ns: int
    sync_ns: int
    available_ns: int                # map only, NOT HT or command permission


def gpu_columns106(batch, *, np, cp):
    """Optional device-side marshalling inside the separately approved mapper.
    Caller pins actual numpy/cupy and active CUDA device/stream. Preserve the raw
    allocation until completion. No interpolation, filter, reordering or map write.
    """
    require(type(batch) is MapInput106 and batch.format == FORMAT
            and type(batch.rows) is bytes and type(batch.count) is int
            and 0 < batch.count <= 48845 and len(batch.rows) == batch.count*40
            and sha256(batch.rows).hexdigest() == batch.cloud_sha, 'input bytes')
    require(cp.__name__ == 'cupy' and np.__name__ == 'numpy', 'CUDA bridge only')
    # Copy bytes once. Never cast a float32 row containing integer bit patterns.
    raw = cp.asarray(np.frombuffer(batch.rows, dtype=np.uint8)).reshape(batch.count, 40)
    require(isinstance(raw, cp.ndarray) and raw.device.id == cp.cuda.runtime.getDevice(),
            'wrong device')
    f, u = raw.view(cp.float32), raw.view(cp.uint32)
    return dict(storage=raw, xyz=cp.ascontiguousarray(f[:, :3]),
                origins=cp.ascontiguousarray(f[:, 5:8]), beam=u[:, 3],
                offset_ns=u[:, 4], firing_ns=u[:, 4].astype(cp.int64)+batch.begin_ns,
                distance=raw.view(cp.float64)[:, 4])


class Feed106:
    """Single-owner, non-reentrant. Call once after physical commit inside page().
    Evidence methods belong to the external observer, not to the policy or GPU.
    A failed call consumes this object, including a failure after a partial write.
    """
    def __init__(self, scope, *, link, current, evidence, push_map):
        require(type(scope) is Scope106 and type(link) is W.Link56, 'scope/link')
        for s in (scope.run, scope.arm):
            name(s)
        for h in scope[2:-1]:
            pin(h)
        require(scope.run not in ('c73g3_a01', 'BS1_INDOOR_01')
                and scope.startup != OLD_PROFILE and scope.startup == current.profile,
                'old or foreign root')
        n = link.native
        current.guard()
        chain(monotonic_ns(), scope.wall_ns)
        require(scope.wall_ns == n.limit and link.run_id == scope.run
                and link.i == n.index == n.remote.n == link.gear == 0
                and current.active is None and n.remote.link is link
                and n.remote.state == 'ready' and not (n.failed or n.closed or link.failed)
                and link.parent == initial(scope.run) and link.last == tuple(n.model) == ROOT,
                'not an unused Indoor link')
        # Includes independent pinning of the original calibration bytes, live table,
        # run/arm, source, device context and pristine mapper for this run.
        require(_table106(n.rays) == scope.table and
                evidence.bound(scope, link, current, push_map, FAMILY, MAPPER) is True,
                'no independent binding')
        self.scope, self.link, self.current = scope, link, current
        self.evidence, self.push_map = evidence, push_map
        self.native, self.remote = n, n.remote
        self.index, self.parent, self.pose, self.gear = 0, link.parent, ROOT, 0
        self.old, self.limit, self.phase = None, scope.wall_ns, 'open'
        self.seen, self.archive = set(), []

    def _live(self, f):
        l, n, r, c, s = self.link, self.native, self.remote, self.current, self.scope
        require(c.active is not None and c.active[0] is f and c.available(f.end_ns) is True
                and l.native is n and n.remote is r and r.link is l and not l.failed
                and not n.closed and not n.failed and l.run_id == s.run and c.profile == s.startup
                and l.i == n.index == r.n == self.index+1 and n.limit == s.wall_ns
                and r.state == ('horizon' if self.index == 2 else 'ready')
                and f.stream_sha256 == l.parent == n.note['stream']
                and n.mac == n.ch.prev.hex(), 'outside committed active page')
        return n

    def append(self, frame, *, receipt, order):
        phase, self.phase = self.phase, 'failed'
        require(phase == 'open' and type(frame) is W.Frame56, 'closed or reentrant')
        self.phase = 'busy'
        try:
            return self._append(frame, receipt, order)
        except BaseException:
            self.phase = 'failed'
            raise

    def _append(self, frame, receipt, order):
        f, i, s = frame, self.index, self.scope
        n = self._live(f)
        require(type(f.i) is int and f.i == i < 3 and type(order['index']) is int
                and order['index'] == i, 'slot')
        raw = f.parts
        eff = W.wire_parts(raw)
        require(type(raw) is tuple and all(type(v) is float for _, d, a in raw for v in (d,a)),
                'command literal')
        permit = order['permit_sha256']
        if i == 0:
            same(raw, W.REST, 'missing first static scan')
            require(permit is None and order['parent'] is None, 'startup')
        else:
            require(pin(permit) not in self.seen and any(d or a for _,d,a in eff),
                    'permit reuse or idle')
            pin(order['parent'])   # navigation token; NOT necessarily the mapper version
        cmd = W.digest([self.parent, s.run, i, raw])
        fields(order, run_id=s.run, source_parent=self.parent, source_kind='native_live',
               command_sha256=cmd, parts=raw, issued=False, authorized=False)
        same((n.parent,n.permit,n.deadline,self.remote.raw,self.remote.permit,self.remote.nonce),
             (self.parent,permit,order['before_mono_ns'],raw,permit,
              W.digest([s.run,self.parent,i,raw,permit])), 'physical reservation')
        fields(f.metadata(), run_id=s.run, scene='indoor', frame_id='map', z=W.Z,
               rig_id=W.RIG, rig_config_sha256=W.RIG_CONFIG, start_pose=self.pose,
               start_gear=self.gear, parent_sha256=self.parent, effective=eff,
               command_sha256=cmd, start_ns=i*W.T, end_ns=(i+1)*W.T)
        expected, gear = W._end(self.pose,self.gear,eff)
        same((n.model,self.link.last,self.link.gear), (f.entity_pose,f.entity_pose,f.gear),
             'entity readback')
        for a,b in ((f.entity_pose,expected),(f.end_pose,expected),(f.entity_pose,f.end_pose)):
            require(physical_delta((*a,f.gear),(*b,gear))['physical'], 'physical endpoint')
        if not i:
            same((*f.end_pose,f.gear), (*ROOT,0), 'moved during stationary scan')
        live = n.raw_view(i)
        require(live.readonly and not f.points.flags.writeable and f.points.flags.c_contiguous
                and live.nbytes == f.points.nbytes == 40*len(f.points)
                and 0 < len(f.points) <= 48845, 'raw callback view')
        body = bytes(live)
        require(body == memoryview(f.points).cast('B') and
                sha256(body).hexdigest() == f.cloud_sha256, 'changed cloud')
        require(_table106(n.rays) == s.table and
                rolling57.verify(body,n.rays,self.pose,eff) == len(f.points), 'rolling hits')
        stream = W.digest([self.parent,s.run,i,cmd,f.cloud_sha256,self.pose,
                           f.end_pose,f.entity_pose,self.gear,f.gear])
        require(stream == f.stream_sha256 and pin(n.mac) not in self.seen, 'payment chain')
        same(receipt,self.current.active[1],'wrong active receipt')
        src = {k:getattr(f,k) for k in ('i','run_id','start_ns','end_ns','parent_sha256',
               'stream_sha256','command_sha256','cloud_sha256','start_gear','gear')}
        u,c = n.note['published_ns'],n.note['callback_ns']
        src.update(source_kind='native_live',published_ns=u,callback_ns=c,rx_ns=n.rx)
        cert = W.digest(['G3-receipt',s.startup,n.mac,src])
        same(receipt,dict(src,source_receipt_sha256=cert),'source receipt')
        fields(n.mark,side='dispatch',slot=i)
        chain(order['checked_mono_ns'],n.mark['checked'],u,c,n.last,n.rx,
              f.received_mono_ns,monotonic_ns())
        if i:
            chain(self.old.available_ns,order['checked_mono_ns'])
        prev = None if not i else self.old.version
        before = s.pristine if not i else self.old.state
        identity = W.digest([FAMILY,s,f.metadata(),n.mac,receipt,order,len(body),prev,before])
        # An external, already anchored observation. Includes checks beyond this
        # transport: actual reservation, selected cut, policy parent, full preflight,
        # original U/V and causal lower bound. Never derive b from callback time.
        paid = self.evidence.paid(s,identity,prev,f,receipt,order)
        require(type(paid) is Paid106 and paid.source == identity
                and paid.previous_version == prev and pin(paid.payment_ref) not in self.seen,
                'unmatched intake')
        chain(paid.lower_ns,u,paid.returned_ns,c)
        chain(paid.earlier_ns,s.wall_ns)
        bound = order['before_mono_ns']
        chain(bound,self.limit)
        require(paid.returned_ns < bound and u < f.received_mono_ns, 'expired publication')
        limit = min(s.wall_ns,paid.earlier_ns,paid.lower_ns+LIMIT,u+LIMIT,c+LIMIT)
        batch = MapInput106(s.generation,i,f.start_ns,f.end_ns,self.pose,f.end_pose,
                 f.entity_pose,W.Z,self.gear,f.gear,eff,prev,before,identity,FORMAT,
                 len(f.points),f.cloud_sha256,body)
        self._live(f)
        entered = monotonic_ns()
        require(entered < limit and self.phase == 'busy'
                and identity == W.digest([FAMILY,s,f.metadata(),n.mac,receipt,order,
                                          len(body),prev,before]), 'late or changed map input')
        out = self.push_map(batch, deadline_ns=limit)
        finished = monotonic_ns()
        require(type(out) is Applied106 and type(out.index) is int
                and type(out.count) is int and type(out.nbytes) is int, 'map application')
        same(out[:8],(identity,s.generation,i,batch.count,len(body),batch.cloud_sha,prev,before),
             'history, count or bytes')
        pin(out.state)
        pin(out.layers)
        require(pin(out.version) not in self.seen and pin(out.kernel_ref) not in self.seen
                and out.version != out.kernel_ref, 'reused publication')
        chain(entered,out.begin_ns,out.sync_ns,out.available_ns,finished)
        require(finished < limit and self.evidence.applied(s,batch,paid,out) is True,
                'unwitnessed or late map update')
        self._live(f)
        require(self.phase == 'busy' and identity == W.digest(
                [FAMILY,s,f.metadata(),n.mac,receipt,order,len(body),prev,before])
                and monotonic_ns() < limit, 'map deadline or changed intake')
        self.seen.update((n.mac,paid.payment_ref,out.kernel_ref,out.version,permit))
        self.archive.append((identity,paid,out,limit))
        self.parent,self.pose,self.gear = stream,f.entity_pose,f.gear
        self.index,self.old,self.limit = i+1,out,limit
        self.phase = 'terminal' if i == 2 else 'open'
        return out, limit
