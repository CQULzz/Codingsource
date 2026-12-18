"""Prospective single-use Indoor host inside a separately approved build.
No launcher, signer, private loop, sensor reader, model choice or grant provider.
Only the trusted root owns this module. See HANDOFF for external obligations.
"""
from copy import deepcopy
from hashlib import sha256
from pathlib import Path
from time import monotonic_ns as now
from typing import NamedTuple

from research.sim.s02.p56 import port56 as W
from research.sim.s02.p57 import binding57 as B
from research.sim.s02.p57.remote57 import Remote57
from research.sim.s02.p69.r3.ledger69 import put, order_key
from research.sim.s02.p69.r3.physical69 import (
    ROOT, PROFILE, initial, physical_delta, fields, same, name, blob,
)
from research.sim.s02.p106 import native106 as P
from research.sim.s02.p110.clock110 import clock, pin, need, validate_epoch
from research.sim.s02.p113.host113 import Host113
from research.terrain.s02.t126 import join126 as J
from .paid115 import check_paid
from .physical115 import inspect_frame

SOURCE = 'ab974d6a9e2b402f3ffe263f2e73c0292c7a7fcdf8879715af8c0441d296ae26'
FEED = '7ab4516c0447f46d8892c09a06c17f57ac567100099d869245ff84002c2b9c77'
JOIN = '5431009fbf2cfb8679a0a638d333bbacaaedbdf2aceb980831f2c73fa3162241'


class Review115(NamedTuple):
    # Read from the independent reviewer. Never derived from the next receipt.
    index: int                     # originating page
    stream: str
    material: str
    token: str                     # direction page
    evidence: str                  # qualification
    nav: str                       # actual navigation parent
    selection: str                 # archived post-score choice
    at_ns: int
    expires: int
    occurrence: object             # None only with explicit active stop
    permit: object
    command: object                # original physical command digest
    first_sha: object              # W.digest([parts,effective,cut])
    reason: object


class _Exchange:
    """Compare the actual reply before T125 uses it. No additional exchange."""
    steps = ('paid','intake126','applied','mapped126','confirmed')

    def __init__(self, outside):
        self.outside = outside
        self.pending = None
        self.joined = False
        self.slot = -1
        self.refs = {}

    def expect(self, i, selected):
        need(self.joined and self.pending is None and (selected is None) == (i == 0)
             and i == self.slot+1 and (not i or tuple(self.refs) == self.steps),
             'payment already armed or wrong origin')
        self.slot, self.refs = i, {}
        self.pending = (i, selected)

    def exchange(self, packet, data):
        r = self.outside.exchange(packet, data)
        if r.kind == 'join126':
            need(not self.joined and self.pending is None, 'duplicate join')
            self.joined = True
        if r.kind in self.steps:
            need(self.slot >= 0 and len(self.refs) < len(self.steps)
                 and r.kind == self.steps[len(self.refs)], 'duplicate or missing map handoff')
            self.refs[r.kind] = pin(r.original)
        if r.kind == 'paid':
            need(self.pending is not None, 'unexpected payment')
            i, expected = self.pending
            self.pending = None
            actual = r.value[3]
            need((i == 0 and actual is None) or
                 (i > 0 and type(actual) is tuple and len(actual) == 7
                  and type(actual[5]) is int and actual == expected),
                 'different original occurrence/preflight')
        # The unchanged custody layer checks ordinal, request bytes, previous,
        # timing, scope, type and value. Failure there also consumes the arm.
        return r


class _Arm:
    def __init__(self, link, out, guard, owner, s, e, limits, profile, grant, cap, scope):
        self.l, self.n, self.out = link, link.native, out
        self.guard, self.o, self.s, self.e, self.scope = guard, owner, s, e, scope
        self.args = limits, profile, grant, cap
        self.phase, self.i = 'new', 0
        self.prior = self.page_id = self.cut = self.selected = None
        self.serial, self.tail = 0, e.plan
        self.used = {link.native.ch.prev.hex()}
        self.archive = []
        self.live_until = e.wall

    def enter(self, required):
        old, self.phase = self.phase, 'failed'
        need(old == required, 'spent or wrong transition')
        self.guard()

    def fresh(self, value):
        need(pin(value) not in self.used, 'replayed original')
        self.used.add(value)
        return value

    def keep(self, label, i, value, leaf=None):
        # Content digest only. Independent receiver must hold the exact bytes.
        self.guard()
        if leaf is None:
            leaf = 'event%03d.json' % self.serial
            value = ('P115/1', self.scope, self.serial, self.tail, label, i, now(), value)
        raw = blob(value) + b'\n'
        prev = self.tail
        key = put(self.out, leaf, raw)
        need(self.o.kept(self.e, self.serial, prev, label, i, leaf, key, raw) is True,
             'no synchronous independent archive')
        self.serial += 1
        self.tail = key
        return key

    def make(self, *, run_id, source_kind, center, startup_sha256, verify_prefix,
             available, guard, out, geometry, initial_parent_sha256, deadline_ns, ground_z_m):
        self.enter('new')
        c, r, n = available.__self__, geometry, self.n
        need(type(c) is B.Current and c.active is None and c.available == available
             and verify_prefix == c.verify_prefix and c.guard is guard is self.guard is n.guard
             and out is self.out and run_id == self.e.run and source_kind == 'native_live'
             and startup_sha256 == c.profile == self.s.startup and center == ROOT[:2]
             and ground_z_m == W.Z and initial_parent_sha256 == self.l.parent
             and deadline_ns == n.limit == self.e.wall and type(r) is Remote57
             and n.remote is r and r.link is self.l and r.n == 0 and r.state == 'ready'
             and not hasattr(n, 'host113'), 'factory identity')
        self.c, self.r = c, r
        limits, profile, grant, cap = self.args
        self.tx = n.host113 = Host113(self.e, limits, self.s, self.l,
            witness=self.o.witness, order_key=order_key, check_paid=check_paid)
        self.tap = _Exchange(self.o.outside)
        self.app = J.open126(scope106=self.s, grant_sha=grant, allocation=cap,
                             profile=profile, link=self.l, current=c, outside=self.tap)
        h = self.h = self.app._h
        need(type(h) is J._Custody126 and type(h.feed) is P.Feed106
             and h.feed is h.arm.feed and h.feed.evidence is h and h.host is self.tx
             and h.ext is self.tap and self.tap.joined and self.app._phase == h.state == 'bound'
             and not h.feed.archive and h.feed.index == self.l.i == r.n == 0
             and not c.active and r.state == 'ready', 'not the sole cold application')
        self.keep('bound', 0, (self.s, grant, cap, h.admission, h.join_ref, h.bound_ref))
        self.phase = 'bound'
        return self

    def bound(self, slot):
        # Never reduce the original Claim.ceiling after issuance. This is the
        # pre-review limit; actual expiration must additionally respect the app.
        need(self.tx.i == slot and self.tx.phase == 'review' and self.r.state == 'ready'
             and self.r.n == self.l.i == slot and self.n.host113 is self.tx,
             'not an unused reservation slot')
        end = self.tx.before_review(*self.tx.auth.limits(self.e, slot))
        end = min(end, self.h.limit, self.live_until)
        need(now() < end, 'stale before review')
        return end

    def start(self):
        self.enter('bound')
        expiry = self.bound(0)
        self.reserve(0, W.REST, expiry, None, None)
        self.phase = 'before'
        return expiry

    def reserve(self, i, raw, expiry, review, first):
        nav = permit = link_ref = None
        if i:
            nav, permit = review.nav, self.fresh(review.permit)
        parent = self.l.parent
        effective = W.wire_parts(raw)
        need(type(raw) is tuple and all(type(z) is tuple and type(z[1]) is type(z[2])
             is float for z in raw) and self.tx.phase == 'ordering' and
             self.tx.parent == parent and self.tx.mac == self.n.ch.prev.hex()
             and self.tx.i == i and self.l.i == self.r.n == i, 'wire or prior')
        if i:
            same(effective, first.effective, 'first wire')
            need(any(d or a for _, d, a in effective), 'idle replacement')
            need(review.command == W.digest([parent,self.e.run,i,raw])
                 and review.first_sha == W.digest([raw,effective,first.cut]),
                 'review not bound to this registered cut')
            registered = now()
            clock(review.at_ns,registered)
            need(registered < expiry, 'expired selection')
            link_ref = self.keep('committed-choice',i,dict(
                review=review, registered_mono_ns=registered, parent=parent,
                parts=raw, effective=effective, cut=first.cut))
        self.keep('attempt', i, (parent, raw, permit, review, expiry))
        self.guard()
        need(now() < expiry <= min(self.tx.maximum, self.h.limit, self.live_until),
             'expired before physical reserve')
        ok = self.r.preflight(i, raw, start=self.l.last, gear=self.l.gear,
                              parent_sha256=parent, permit_sha256=permit)
        stamp = now()
        nonce = W.digest([self.e.run, parent, i, raw, permit])
        need(ok is True and self.r.state == 'reserved' and self.r.nonce == nonce
             and stamp < expiry, 'not reserved')
        same(self.r.raw, raw, 'preflight changed wire')
        if i:
            ref = self.o.preflight(self.e, i, link_ref, review, nonce, stamp)
            self.selected = (nav, review.token, review.evidence, permit, review.occurrence,
                             review.at_ns, self.fresh(ref))
            pin(link_ref)
        order = dict(run_id=self.e.run, index=i, parent=nav, source_parent=parent,
                     parts=raw, source_kind='native_live', checked_mono_ns=stamp,
                     before_mono_ns=expiry, issued=False, authorized=False,
                     permit_sha256=permit, command_sha256=W.digest([parent,self.e.run,i,raw]),
                     binding=order_key(self.scope,i,parent,nav,raw,stamp,expiry,permit,link_ref))
        env = dict(order=order, nonce=nonce, linkage=link_ref)
        reservation = self.keep('reserved', i, env)
        self.tx.reserved(self.scope, nav, reservation, env)
        self.order = order
        if i:
            self.cut = dict(cut=first.cut, effective=effective, selection=self.selected,
                            reservation=reservation, registered_mono_ns=registered,
                            command=order['command_sha256'], wire=W.digest(raw),
                            token=nav, stream=parent, linkage=link_ref)
            self.keep('registered', i, self.cut)
        need(now() < expiry, 'reservation expired')

    def save(self, leaf, payload):
        # Called by binding57 exactly three times per complete page.
        i = self.i
        step = self.phase
        need(step in ('before','paid','page') and leaf == step+str(i)+'.json',
             'unexpected save')
        self.enter(step)
        if step == 'before':
            fields(payload,slot=i,parts=self.order['parts'],parent=self.l.parent,
                   permit=self.order['permit_sha256'])
            need(len(self.archive) == i == self.tx.i and self.c.active is None
                 and self.tx.phase == 'reserved' and self.r.state == 'reserved'
                 and self.order['checked_mono_ns'] <= payload['mono']
                 < self.order['before_mono_ns'], 'prior callback not archived')
            self.keep(step,i,payload,leaf)
            need(now() < self.order['before_mono_ns'], 'before archive late')
            self.phase = 'paid'
        elif step == 'paid':
            need(self.tx.phase == 'pending' and self.r.state == 'issued'
                 and self.n.index == self.l.i == i+1 and self.c.active is None,
                 'unsent or duplicate receipt')
            fields(payload['receipt'],i=i,parent_sha256=self.order['source_parent'],
                   command_sha256=self.order['command_sha256'])
            self.paid = deepcopy(payload)
            self.paid_id = self.keep(step,i,payload,leaf)
            self.phase = 'active'
        else:
            need(self.c.active is not None and self.c.active[0] is self.frame
                 and self.c.available(self.frame.end_ns), 'archive outside live callback')
            same(payload['answer'], self.answer, 'answer changed')
            same({k:payload[k] for k in self.paid}, self.paid, 'page replaced payment')
            seal = self.keep(step,i,payload,leaf)
            done = self.answer['mode'] != 'move'
            need(self.o.retired(self.e,i,self.paid_id,self.measured_id,self.record,
                                seal,self.page_id,self.h.previous,done) is True,
                 'page not retired or outstanding rights')
            self.guard()
            need(now() < self.live_until, 'late callback archive')
            self.archive.append(seal)
            self.i += 1
            self.phase = 'tail' if done else 'before'

    def ingest(self, f, receipt):
        i, h, tx = self.i, self.h, self.tx
        order, cut = self.order, self.cut
        need(tx.i == i and tx.phase == 'pending' and self.c.active[0] is f
             and self.r.n == i and self.r.state == 'issued', 'wrong measured slot')
        same(self.paid, dict(frame=f.metadata(),n=len(f.points),receipt=receipt,
                             mac=self.n.mac,dispatch=self.n.mark), 'changed saved callback')
        d = inspect_frame(link=self.l, current=self.c, remote=self.r, frame=f,
                          receipt=receipt, order=order, previous=self.prior,
                          startup=self.s.startup, wall_now=now())
        self.fresh(d['mac'])
        need((cut is None) == (i == 0), 'wrong prior cut')
        if i:
            d['delta']['odo_to_cut'] = physical_delta(d['arrived'], cut['cut'])
            d['delta']['entity_to_cut'] = physical_delta(d['physical'], cut['cut'])
        self.measured_id = self.keep('measured',i,dict(frame=f.metadata(),receipt=receipt,
            data=d,order=order,reservation=tx.reservation,cut=cut))
        limit = tx.measured(d,self.measured_id)
        if i:
            fields(cut, reservation=tx.reservation, command=d['command'], wire=d['wire'],
                   effective=d['effective'], token=order['parent'], stream=f.parent_sha256,
                   selection=self.selected)
            need(d['delta']['odo_to_cut']['same_literal']
                 and d['delta']['entity_to_cut']['physical'], 'different real first cut')
            clock(cut['registered_mono_ns'], d['dispatch']['checked'], d['submitted'])
        else:
            same(d['arrived'], (*ROOT,0), 'nonstationary startup')
        self.guard()
        need(now() < limit and tx.phase == 'intake', 'late measured payment')
        self.r.commit(i,order['parts'],end=f.entity_pose,gear=f.gear,
                      stream_sha256=f.stream_sha256)
        self.tap.expect(i,self.selected)
        offer = self.app.ingest(f, receipt=receipt, order=order)
        a, feed = h.arm, h.feed
        need(h is self.app._h and h.host is self.n.host113 is tx and h.index == i
             and self.app._phase == h.state == 'material' and self.tap.pending is None
             and tx.phase == ('terminal' if i == 2 else 'review')
             and feed.phase == ('terminal' if i == 2 else 'open')
             and (offer is None) == (i == 2) and a.feed is feed and feed.old is a.applied
             and feed.index == len(feed.archive) == tx.i == i+1 and feed.parent == tx.parent
             and feed.archive[-1] == (tx.source,h.payment,a.applied,limit)
             and a.applied.version == h.m.token == tx.version
             and h.deadline == feed.limit == tx.limit == limit and h.limit <= limit
             and h.receipt == d['source_receipt_sha256'] and self.c.active[0] is f,
             'handoff not complete')
        self.live_until = h.limit
        self.material = self.fresh(h.material_ref)
        refs = self.tap.refs
        need(tuple(refs) == self.tap.steps and refs['paid'] == h.paid_ref
             and refs['intake126'] == h.joined and refs['applied'] == h.applied_ref
             and refs['confirmed'] == self.material, 'different map reply originals')
        self.keep('material',i,(self.measured_id,tx.reservation,h.payment.payment_ref,
            h.paid_ref,h.joined,h.map_ref,h.applied_ref,refs['mapped126'],self.material,
            tx.source,tx.version,
            tx.state,h.deadline,self.live_until))
        need(now() < self.live_until, 'expired confirmed material')
        return d, offer

    def decide(self, i, f, d, offer, result, book):
        h = self.h
        need(self.app._phase == h.state == 'qualified' and offer is h.blind
             and book is self.app._history[-1][1] and not result.page.terminal,
             'no current active qualification')
        fields11 = self.app.fields125()
        need(len(fields11) == 11 and h.state == self.app._phase == 'projected',
             'no post-score projection')
        # The policy gets the agreed numerical projection only. The independent
        # reviewer separately holds original occurrences, decisions and receipts.
        top = self.bound(i+1)
        start = now()
        need(start < top, 'late post-score input')
        choice = self.o.math.offer(*fields11)
        need(now() < top, 'late post-score proposal')
        rv = self.o.review(self.e,i,result.evidence,choice,top)
        need(type(rv) is Review115 and type(rv.index) is int and rv.index == i
             and rv.stream == d['stream'] and rv.material == h.m.token
             and rv.token == result.page.token and rv.evidence == result.evidence,
             'foreign review')
        pin(rv.nav)
        self.fresh(rv.selection)
        clock(result.qualified_ns,start,rv.at_ns,now())
        clock(rv.expires,top)
        self.live_until = rv.expires
        need(now() < rv.expires, 'late decision')
        self.keep('review', i, rv)
        need(now() < rv.expires and self.c.active[0] is f, 'late decision archive')
        if rv.occurrence is None:
            need(rv.permit is rv.command is rv.first_sha is None
                 and type(rv.reason) is str and rv.reason.strip()
                 and self.r.state == 'ready', 'no unapproved fallback')
            ref = self.fresh(self.app.close())
            need(self.app._phase == h.state == 'closed', 'early end not held')
            return dict(mode='stop',reason=rv.reason), ref
        need(rv.reason is None and pin(rv.occurrence) in result.eligible,
             'unqualified move')
        (j,) = (k for k,z in enumerate(result.words) if z[0] == rv.occurrence)
        path = book.paths[j]
        need(type(path.source_index) is int and 0 <= path.source_index < len(book.rows)
             and result.words[j][1][0] == 'supported' and result.diagnostics[j][6] is True,
             'no supported first packet')
        first = book.rows[path.source_index].packets[0]
        self.prior = dict(physical=d['physical'],stream=d['stream'],token=rv.nav,
                          callback_ns=d['callback_ns'])
        self.reserve(i+1,first.parts,rv.expires,rv,first)
        return dict(mode='move',parts=first.parts,permit_sha256=rv.permit,
                    before_mono_ns=rv.expires), self.tx.reservation

    def page(self, frame, *, receipt, final):
        self.enter('active')
        i, h, a = self.i, self.h, self.app
        need(frame.i == i == len(a._history) == len(self.archive) and final is (i == 2)
             and self.c.active[0] is frame, 'outside this callback')
        self.frame = frame
        d, offer = self.ingest(frame,receipt)
        self.guard()
        prior_charges = h.charges
        if final:
            result = a.settle()
            need(a._phase == h.state == 'closed' and result.page.terminal
                 and not result.words and not result.eligible and not result.keys
                 and result.debit_ref is None and h.charges == prior_charges
                 and self.tx.phase == 'terminal' and self.r.state == 'horizon',
                 'terminal order or motion')
        else:
            book = self.o.blind.collect(offer)
            need(book is not None and now() < self.live_until, 'missing or late full book')
            result = a.publish(book)
        need(a._history[-1][0] is result and result.page.material is h.m
             and result.page.receipt == h.current_commit and h.cap-h.charges == h.arm.remaining
             and result.stop[0] == 'supported' and self.c.active[0] is frame,
             'unsafe stop or undelivered publication')
        clock(h.m.material_ready_ns,result.page.published_ns,result.qualified_ns,now())
        need(now() < self.live_until,'expired qualification')
        evidence = self.fresh(result.evidence)
        if final:
            answer, closure = dict(mode='settled'), evidence
        else:
            answer, closure = self.decide(i,frame,d,offer,result,book)
        prev = self.page_id
        record = dict(scope=self.scope, i=i, parent=prev, callback=self.paid_id,
                      measured=self.measured_id, stream=d['stream'], source=self.tx.source,
                      payment=h.payment.payment_ref, confirmed=self.material, map=h.m.token,
                      direction=result.page.token, commit=h.current_commit, evidence=evidence,
                      published=result.page.published_ns, qualified=result.qualified_ns,
                      charge=(prior_charges,h.charges,h.arm.remaining),
                      application_tail=h.previous, answer=answer, closure=closure)
        self.page_id = W.digest(['P115/page',record])
        self.record = self.keep('record',i,record,'record%d.json'%i)
        answer = dict(answer,page_sha256=self.page_id,parent_page_sha256=prev,
                      record_sha256=self.record)
        self.answer = deepcopy(answer)
        need(now() < self.live_until and self.c.active[0] is frame,'late record')
        self.phase = 'page'
        return answer

    def finish(self, result):
        self.enter('tail')
        k = self.i
        need(1 <= k <= 3 and k == self.l.i == self.n.index == self.r.n == self.tx.i
             == len(self.archive) == len(self.h.feed.archive) == len(self.app._history)
             and self.app._phase == self.h.state == 'closed' and self.c.active is None
             and self.r.state == ('horizon' if k == 3 else 'ready')
             and self.tx.phase == ('terminal' if k == 3 else 'ordering')
             and self.n.closed and not self.n.failed and not self.l.failed
             and result['outcome'] == ('settled' if k == 3 else 'stop')
             and result['ns'] == k*W.T and result['frames'] == k
             and result['stop']['hold_ns'] >= 150_000_000, 'missing physical hold')
        self.keep('physical-hold',k-1,(tuple(self.archive),result['stop'],result['outcome']))
        self.guard()
        need(now() < min(self.tx.persist,self.e.wall), 'expired after hold')
        self.phase = 'spent'
        return dict(result, tail115=self.tail, event_count115=self.serial)


def drive115(*,link,out,guard,owner,scope106,epoch,start_limits,profile,grant_sha,
             allocation,source,registration):
    """One held link from the newly admitted root. The supervisor owns failure
    logging, independent STOP, revocation and teardown even if this never returns.
    """
    s, e, n = scope106, epoch, link.native
    validate_epoch(e)
    guard()
    need(type(s) is P.Scope106 and type(link) is W.Link56 and n.guard is guard
         and n.limit == e.wall == s.wall_ns and link.run_id == e.run == s.run
         and link.parent == initial(e.run) and n.index == link.i == link.gear == 0
         and tuple(n.initial) == tuple(n.model) == link.last == ROOT and
         not (link.failed or n.closed or n.failed or hasattr(n,'remote') or hasattr(n,'host113'))
         and pin(s.startup) != PROFILE and type(profile) is bytes
         and sha256(profile).hexdigest() == PROFILE and type(allocation) is int
         and 1 <= allocation <= 58081 and isinstance(out,Path) and out.is_absolute()
         and out.resolve(strict=True) == out and out.is_dir(), 'not a pristine new Indoor root')
    scope = dict(run=e.run,arm=e.arm,source=name(source),registration=pin(registration),
                 plan_sha256=e.plan)
    need(P is J.D.P and Host113 is J.Host113 and
         sha256(Path(P.__file__).read_bytes()).hexdigest() == FEED and
         sha256(Path(J.__file__).read_bytes()).hexdigest() == JOIN,
         'wrong feed or duplicate handoff')
    # Required even if all local bytes match. No default, bypass or signature.
    need(owner.prelocked(SOURCE,e,start_limits,s,pin(grant_sha),allocation,PROFILE,
                         scope.copy(),link,out,guard) is True,'independent root required')
    arm = _Arm(link,out,guard,owner,s,e,start_limits,profile,grant_sha,allocation,scope)
    try:
        result = B.run(link,arm.make,s.startup,guard,arm.save,out,ground_z_m=W.Z)
        return arm.finish(result)
    except BaseException:
        arm.phase = 'failed'
        raise
