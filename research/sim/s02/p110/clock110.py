"""Indoor three-slot supplement for a NEW trusted build. No grant, signer or launch.
owner is bound by the independent build, never supplied by the policy. See PORT.
This observer must not replace the physical, permit, order_key or MAC checks.
"""
from time import monotonic_ns
from typing import NamedTuple
from struct import pack

WINDOW = 30_000_000_000
TURN = 100_000_000
CHANNELS = ('clock', 'state_estimation', 'registered_scan')
MAX = (1 << 63) - 1


def need(ok, name):
    if not ok:
        raise ValueError('P110/' + name)


def clock(*xs):
    need(all(type(x) is int and 0 < x <= MAX for x in xs) and
         all(a <= b for a, b in zip(xs, xs[1:])), 'monotonic clock')
    return xs[-1]


def pin(x):
    need(type(x) is str and len(x) == 64 and x != '0'*64 and
         all(c in '0123456789abcdef' for c in x), 'source anchor')
    return x


class Epoch(NamedTuple):
    run: str
    arm: str
    session: str
    startup: str
    generation: str               # mapper
    plan: str
    time_domain: str              # independent boot and clock relation
    subscriptions: str            # single externally witnessed subscriber generation
    start: int
    wall: int


class Limits(NamedTuple):
    clock_ns: int
    odom_ns: int
    cloud_ns: int
    grant_ns: int
    gpu_ns: int
    guard_ns: int
    other_ns: int                 # min of all other continuing ceilings


def validate_epoch(epoch):
    need(type(epoch) is Epoch, 'time context')
    for x in (epoch.run, epoch.arm):
        need(type(x) is str and x.strip(), 'label')
    need(epoch.run not in ('BS1_INDOOR_01', 'c73g3_a01'), 'legacy run')
    for h in epoch[2:8]:
        pin(h)
    b = clock(epoch.start)
    clock(b + WINDOW, epoch.wall)
    need(epoch.wall == b + 240_000_000_000, 'wall registration')


def cap(epoch, limits, *, previous=None):
    """Absolute ns. Owner and cell both apply before a review or reservation.
    previous=(continuing_cap, last_U, last_C); never inherit a spent grant.
    Each independently inapplicable bound must be explicitly attested as W.
    """
    validate_epoch(epoch)
    need(type(limits) is Limits, 'limits')
    b = epoch.start
    for limit in limits:
        clock(limit, epoch.wall)
    bound = min(epoch.wall, b+WINDOW, *limits)
    if previous is not None:
        need(type(previous) is tuple and len(previous) == 3, 'prior')
        old, u, c = previous
        clock(b, u, c)
        clock(old, epoch.wall)
        need(u < old, 'spent late')
        bound = min(bound, old, u+WINDOW, c+WINDOW)
    need(bound > b, 'empty window')
    return bound


def positions(parts):
    """Same cumulative double sequence as wire.path, NOT a sum of effective legs.
    Explicit big-endian 8-byte bit fields for handoff, no native struct padding.
    """
    need(type(parts) in (tuple,list) and 1 <= len(parts) <= 256, 'legs')
    d = a = 0.
    prev = 0
    out = []
    for t, ds, da in parts:
        need(type(t) is int and prev < t <= TURN and
             type(ds) is type(da) is float, 'literal')
        d += ds
        a += da
        out.append((t, pack('>d', d), pack('>d', a)))
        prev = t
    need(prev == TURN, 'tail')
    return tuple(out)


class Claim(NamedTuple):
    epoch: Epoch
    index: int
    ticket: str                    # uniquely authenticated original, not this tuple's hash
    reservation: str
    parent: str
    command: str
    nonce: str
    checked: int
    expires: int
    ceiling: int                   # independent per-order ceiling before expiry selection
    raw_digest: str
    wire: tuple
    permit: object
    previous_mac: str


def matching(a, e, i, parent, before, raw, permit, nonce, expires, received,
             ceiling, digest):
    """Private order vs external precommitted claim. Original reservation,
    approval, order_key, linkage, token, CDR and source verified separately.
    """
    need(type(a) is Claim and type(a.epoch) is Epoch and a.epoch == e and
         type(a.index) is type(i) is int and a.index == i and 0 <= i < 3,
         'session or slot')
    validate_epoch(a.epoch)
    pin(a.ticket)
    pin(a.reservation)
    need(pin(a.parent) == pin(parent) and pin(a.previous_mac) == pin(before),
         'ancestry')
    need(pin(a.command) == digest([parent,e.run,i,raw]) and
         pin(a.nonce) == pin(nonce) == digest([e.run,parent,i,raw,permit]) and
         pin(a.raw_digest) == digest(raw) and a.permit == permit and
         a.wire == positions(raw), 'wire identity')
    if i:
        pin(permit)
        need(any(d or r for t,d,r in raw), 'idle replacement')
    else:
        need(permit is None and raw[0][1] == raw[0][2] == 0. and len(raw) == 1, 'first rest')
    clock(e.start, a.checked, received)
    need(a.checked > e.start, 'order origin')
    clock(expires, a.ceiling, ceiling)
    clock(a.expires)
    need(expires == a.expires and received < expires, 'late or extended order')


class Session110:
    """One private SingleThreadedExecutor. No recovery inside this instance.
    Any exception is terminal, including a missing completion after an attempt.
    """
    def __init__(self, port, owner, epoch, limits):
        self.state = 'failed'
        self.p, self.owner, self.e = port, owner, epoch
        self.bound = cap(epoch, limits)
        cfg = port.req
        self.last = clock(cfg['start']['mono'])
        need(self.last == epoch.start and cfg['tag'] == epoch.run and
             cfg['key'] == 'in_rate' and type(cfg['limit']) is int and
             cfg['limit'] == 240 and not hasattr(port,'subs'), 'private cfg')
        need(owner.confirm_start(epoch,limits,cfg) is True, 'independent origin')
        self.i, self.spent = 0, set()
        self.edge = self.parent = self.mac = None
        self.pre = self._read(self.bound)
        need(self.pre > epoch.start, 'not strictly before subscriber creation')
        self.state = 'creating'

    def _read(self, bound):
        self.last = clock(self.last, monotonic_ns())
        need(self.last < bound, 'expired')
        return self.last

    def _enter(self, state):
        old, self.state = self.state, 'failed'
        need(old == state, 'phase')

    def attached(self):
        self._enter('creating')
        self.post = self._read(self.bound)
        p = self.p
        need(tuple(p.types) == CHANNELS + ('refusal',) and len(p.subs) == 4 and
             len({id(x) for x in p.subs}) == 4, 'subscriber set')
        self.subs, self.pub, self.ex = tuple(p.subs), p.pub, p.ex
        need(self.owner.confirm_creation(self.e,self.pre,self.post,self.subs,
                                         self.pub,self.ex) is True, 'creation proof')
        self.state = 'ready'

    def _live(self):
        p = self.p
        need(p.ex is self.ex and p.pub is self.pub and len(p.subs) == 4 and
             tuple(p.types) == CHANNELS + ('refusal',) and
             all(a is b for a,b in zip(self.subs,p.subs)) and
             self.owner.live_local(self.e,self.subs) is True, 'detached generation')

    def reserve(self, i, parent, before, received, limits):
        # On authenticated reserve receipt, before the original geometry preflight.
        self._enter('ready')
        self._live()
        need(type(i) is int and i == self.i < 3 and self.p.count == i, 'slot')
        if i:
            need(self.parent == parent and self.mac == before, 'prior receipt')
        clock(self.last, received)
        self.last = received
        self.bound = min(self.bound, cap(self.e, limits, previous=self.edge))
        self.parent, self.mac = pin(parent), pin(before)
        self._read(self.bound)
        need(self.owner.check_reserve(self.e,i,parent,before,received,limits) is True,
             'unwitnessed reserve')
        self.state = 'reserved'

    def stage(self, raw, permit, nonce, expires, received, step_mac, digest):
        # After the original nonce + deadline checks. No blocking call inside permit.
        self._enter('reserved')
        self._live()
        clock(self.last, received)
        self.last = received
        clock(expires, self.bound)
        self._read(expires)
        single = self.owner.order_ceiling(self.e,self.i)
        clock(single,self.e.wall)
        a = self.owner.original_once(self.e,self.i,pin(step_mac))
        matching(a,self.e,self.i,self.parent,self.mac,raw,permit,nonce,expires,
                 received,self.bound,digest)
        need(a.ceiling == min(self.bound,single), 'foreign ceiling')
        need(a.ticket not in self.spent, 'ticket replay')
        self.spent.add(a.ticket)
        self.a = a
        self._read(expires)
        self.state = 'staged'

    def prepare(self, i, cmd):
        # After cmd construction but BEFORE entering permit. Preserve on all exits.
        self._enter('staged')
        self._live()
        a = self.a
        need(type(i) is int and i == a.index and self.p.deadline == a.expires, 'dispatch')
        body = self.p.serialize(cmd)
        need(type(body) is bytes and self.owner.arm_once(a,body) is True, 'no attempt anchor')
        self.body, self.cmd = body, cmd
        self._read(a.expires)
        self.state = 'armed'

    def publish(self, cmd, origin, timely):
        # Inside the existing permit, after original self.save of the SAME bytes.
        self._enter('armed')
        p, a = self.p, self.a
        self._live()
        need(p.frames[-1][0] == 'planar_trajectory' and p.frames[-1][2] == self.body
             and p.deadline == a.expires and p.count == a.index and
             cmd is self.cmd, 'changed command')
        need((self.i == 0 and origin is None) or
             (self.i > 0 and type(origin) is int and origin == self.edge[2]), 'origin')
        # Bound from the final monotonic read through irrevocable submission.
        # Includes preemption and the original timely() check. Never estimated.
        slack = self.owner.open_local(a)
        clock(slack)
        self.u = p.pub_ns = self._read(a.expires - slack)
        if self.i:
            timely(origin,self.u)
        # One local nonblocking, pre-reserved store. Never wait for V in ROS.
        need(self.owner.begin_local(a,self.u) is True, 'not committed to attempt')
        try:
            self.pub.publish(cmd)
        except BaseException:
            self.owner.failed_local(a,self.u,monotonic_ns())
            raise
        v = monotonic_ns()
        need(self.owner.returned_local(a,self.u,v) is True, 'missing return observation')
        self.v = self.last = clock(self.u,v)
        need(v < a.expires, 'return crossed expiry')
        if self.i:
            timely(origin,v)
        self.state = 'published'
        return v

    def sent(self, stream, mac):
        # Only after the original three CDRs, physical readback, g.commit and ch.send.
        self._enter('published')
        self._live()
        c = self.p.first_rx
        self.last = clock(self.v,c)
        need(self.p.count == self.i+1 and self.p.pub_ns == self.u and
             self.owner.sealed_payment(self.a,self.u,self.v,c,pin(stream),pin(mac)) is True,
             'incomplete payment')
        self.parent, self.mac = stream, mac
        self.edge = (self.bound,self.u,c)
        self.i += 1
        self.state = 'terminal' if self.i == 3 else 'ready'


class Forward110:
    """Host-local arithmetic for the original reservation owner. No dispatch.
    Independent continuing limits must already include the current GPU intake.
    Never adjust an issued order or recycle its one-shot ceiling.
    """
    def __init__(self, epoch, start_limits, initial_parent):
        self.e, self.parent = epoch, pin(initial_parent)
        self.bound = cap(epoch,start_limits)
        self.earlier = min(*start_limits)
        self.i, self.edge, self.phase = 0, None, 'review'

    def before_review(self, i, limits, single_limit):
        old,self.phase = self.phase,'failed'
        need(old=='review' and type(i) is int and self.i==i<3, 'review sequence')
        self.bound = min(self.bound,cap(self.e,limits,previous=self.edge))
        self.earlier = min(self.earlier,*limits)
        clock(single_limit,self.e.wall)
        self.maximum = min(self.bound,single_limit)
        self.single = single_limit
        need(clock(self.e.start,monotonic_ns()) < self.maximum, 'before review')
        self.phase='ordering'
        return self.maximum

    def reserved(self, order):
        old,self.phase = self.phase,'failed'
        # Owner additionally calls check_order110 on the actual journal row.
        need(old=='ordering' and order['source_parent']==self.parent and
             type(order['index']) is int and order['index']==self.i and
             order['run_id']==self.e.run, 'reservation sequence')
        self.exp = order['before_mono_ns']
        clock(self.exp,self.maximum)
        need(clock(self.e.start,order['checked_mono_ns'],monotonic_ns()) < self.exp,
             'frozen expiry')
        self.phase='ordered'

    def measured(self, data, v, page_limits):
        # Called after the owner's original measured journal append, before
        # exposing the page. v is the independently held private return.
        old,self.phase = self.phase,'failed'
        need(old=='ordered' and type(data['i']) is int and data['i']==self.i, 'payment')
        u,c = data['submitted'],data['callback_ns']
        t = clock(self.e.start,u,v,c,data['received'],monotonic_ns())
        need(v < self.exp, 'late publisher return')
        self.edge = self.bound,u,c
        self.bound = min(self.bound,cap(self.e,page_limits,previous=self.edge))
        self.earlier = min(self.earlier,*page_limits)
        self.parent = pin(data['stream'])
        self.i += 1
        need(t < self.bound, 'paid but stale')
        self.phase = 'terminal' if self.i==3 else 'review'
        return self.bound
