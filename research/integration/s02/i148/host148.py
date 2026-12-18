"""I148/1. Trusted cold root candidate only. No CLI, issuer or fallback.

The external supervisor must authenticate the actual assembly, ownership of
the independent transactions and the channels BEFORE loading this module.
"""
from hashlib import sha256
from pathlib import Path

from research.sim.s02.p115 import host115 as H
from research.terrain.s02.t125 import blind125 as D, custody125 as U
from research.terrain.s02.t119 import contract119 as C
from research.navigation.s02.n137.review137 import Match137
from research.theory.s02.a110 import compare110 as A
from .domains148 import BlindClient, MathClient

need = H.need


class _Returned:
    """Tap only successful original replies on their way to P115._Exchange.

    The independent receiver is across a bound channel. Do not send View128
    back to either math domain, re-sign a reply or query it a second time.
    """
    kinds = ('paid', 'originals', 'book', 'qualification', 'projection',
             'settlement', 'settle_order', 'final', 'early_stop')

    def __init__(self, peer):
        self.peer = peer
        self.pages = []
        self.retired = 0
        self.busy = False

    def exchange(self, packet, data):
        need(not self.busy, 'I148 spent exchange')
        self.busy = True
        r = self.peer.exchange(packet, data)
        need(type(r) is U.Reply122 and r.request == sha256(packet).hexdigest(),
             'I148 original exchange lost')
        if r.kind == 'paid':
            need(self.retired == len(self.pages) < 3, 'I148 unretired previous page')
            self.pages.append({})
        if r.kind in self.kinds:
            need(len(self.pages) == self.retired+1 and r.kind not in self.pages[-1],
                 'I148 duplicate or unanchored item')
            if r.kind == 'book':
                need(self.pages[-1]['originals'].value[1] == data,
                     'I148 bytes differ from independent originals')
            self.pages[-1][r.kind] = r
        self.busy = False
        return r


def _physical_head(book, result, matched, i):
    """Check the N137 suggestion, not the first nominal route or cheapest alias."""
    ids = tuple(result.words[p][0] for p in matched.eligible_positions)
    need(ids == result.eligible and len(matched.rows) == len(book.paths) ==
         len(result.words) == len(result.diagnostics), 'I148 denominator')
    p = matched.suggested_position
    if not ids:
        need(p is matched.suggested_occurrence is matched.first_packet is
             matched.source_index is None, 'I148 empty mismatch')
        return None
    need(type(p) is int and p == matched.eligible_positions[0] and
         ids[0] == matched.suggested_occurrence, 'I148 first occurrence drift')
    cut = book.paths[p]
    j = cut.source_index
    first = book.rows[j].packets[0]
    need(j == matched.source_index and matched.first_packet is first and
         result.words[p][1][0] == 'supported' and result.diagnostics[p][6] is True
         and cut.offer_ns == cut.count*D.T <= (2-i)*D.T and
         first.end_ns == D.T and D.wire(H.W.wire_parts(first.parts)) ==
         D.wire(first.effective) and any(d or a for t,d,a in first.effective),
         'I148 no supported non-idle packet')
    (head,) = (z.position for z in book.paths if z.source_index == j and z.count == 1)
    need(head in matched.eligible_positions and result.words[head][1][0] == 'supported'
         and result.diagnostics[head][6] is True, 'I148 missing separate stop')
    return first


class _Owner:
    def __init__(self, authority, before, after, receiver, service, guard):
        need(len({id(x) for x in (authority,before,after,receiver)}) == 4 and
             all(callable(getattr(x,name,None)) for x,names in (
                 (authority,('prelocked','decide148','kept','retired','preflight')),
                 (before,('exchange',)),(after,('exchange',)),
                 (receiver,('exchange','record','retire','prefix')))
                 for name in names), 'I148 endpoints')
        need(service.P.READER_REVISION == 'N100/1.world-closed'
             and service.P.geometry is service.B.geometry and
             service.T.OFF == C.OFF and service.DT == D.T == H.W.T and
             H.J.D.C is U.C is C and H.J.D.P is U.P is H.P,
             'I148 mixed application imports')
        self.external = authority
        self.witness = authority.witness
        self.prelocked = authority.prelocked
        self.blind, self.math = BlindClient(before), MathClient(after)
        self.outside = _Returned(receiver)
        self.matcher = Match137(D,C,service,A,pulse=guard)
        self.reviews, self.refs, self.records = [], [], []
        self.arm = None

    def _paid(self, i):
        arm = self.arm
        h = arm.h
        need(i == arm.i == h.index == self.outside.retired and
             len(self.outside.pages) == i+1 and arm.c.active[0] is arm.frame and
             arm.c.available(arm.frame.end_ns) is True, 'I148 stale callback')
        tx = self.outside.pages[i]
        paid = tx['paid']
        need(paid.original == h.paid_ref and paid.value[0] is h.payment and
             h.receipt == h.m.binding[5] and h.m.binding[13] == h.payment.source
             and h.m.binding[2] == arm.frame.stream_sha256 and
             h.m.binding[1] == i and h.m.binding[6][:3] == (i,i*D.T,(i+1)*D.T),
             'I148 paid binding')
        seen = paid.value[3]
        if i == 0:
            need(seen is None and arm.selected is None, 'I148 unexpected prior')
            return tx, None
        rv, ref = self.reviews[i-1], self.refs[i-1]
        old = arm.app._history[i-1][0].page
        expected = (rv.nav,rv.token,rv.evidence,rv.permit,rv.occurrence,rv.at_ns,ref)
        need(type(seen) is tuple and len(seen) == 7 and
             D.wire(seen) == D.wire(expected) == D.wire(arm.selected) and
             rv.token == old.token == h.m.binding[3] and
             rv.material == old.material.token == h.m.binding[14] and
             rv.stream == arm.frame.parent_sha256 and
             rv.command == arm.frame.command_sha256 and h.m.history == old.risk and
             rv.first_sha == H.W.digest([arm.frame.parts,arm.frame.effective,arm.cut['cut']]),
             'I148 paid a different occurrence, cut or version')
        return tx, (rv,ref,seen)

    def review(self, e, i, evidence, choice, top):
        a = self.arm
        need(e is a.e and type(i) is int and i == len(self.reviews) == len(self.refs)
             and i in (0,1) and a.app._phase == a.h.state == 'projected' and
             len(a.app._history) == i+1 and H.now() < top <= a.live_until,
             'I148 wrong review slot')
        tx, prior = self._paid(i)
        result, book, applied, blind_sha = a.app._history[i]
        need(tuple(tx) == ('paid','originals','book','qualification','projection')
             and tx['book'].original == a.h.plan_ref and
             tx['qualification'].original == result.evidence == evidence and
             applied is a.h.arm.applied and result.page.material is a.h.m and
             book.blind_sha == blind_sha and a.h.current_commit == result.page.receipt,
             'I148 unbound publication')
        matched = self.matcher.compare(i,evidence,choice,book=book,result=result,
            originals=tx['originals'].value,receipt=a.h.receipt,
            payment_ref=a.h.payment.payment_ref,prior=prior)
        first = _physical_head(book,result,matched,i)
        a.guard()
        begin = H.now()
        need(begin < top and a.c.active[0] is a.frame, 'I148 cold review expired')
        # This is the independent decision/archival authority, not a policy.
        # It must verify the original scope and all underlying evidence itself.
        rv = self.external.decide148(e,i,evidence,choice,top,matched)
        end = H.now()
        need(type(rv) is H.Review115 and type(rv.at_ns) is type(rv.expires) is int
             and begin <= rv.at_ns <= end < rv.expires <= top
             and rv.occurrence == matched.suggested_occurrence,
             'I148 absent review, late decision, or substituted alias')
        if first is not None:
            digest = H.W.digest([first.parts,first.effective,first.cut])
            need(rv.command == H.W.digest([a.frame.stream_sha256,e.run,i+1,first.parts])
                 and rv.first_sha == digest == D.pin([first.parts,first.effective,first.cut]),
                 'I148 foreign head')
        self.reviews.append(rv)
        return rv  # P115 verifies the exact Review115, commits and preflights.

    def preflight(self, e, i, link_ref, review, nonce, stamp):
        need(e is self.arm.e and i == len(self.refs)+1 == len(self.reviews) and
             review is self.reviews[-1] and review.occurrence is not None,
             'I148 unreviewed reservation')
        ref = self.external.preflight(e,i,link_ref,review,nonce,stamp)
        self.refs.append(C.pin(ref))
        return ref

    def kept(self, e, serial, prev, label, i, leaf, key, raw):
        ack = self.external.kept(e,serial,prev,label,i,leaf,key,raw)
        need(ack is True, 'I148 original archive missing')
        if label != 'record':
            return ack
        a = self.arm
        need(e is a.e and i == len(self.records) and leaf == 'record%d.json'%i,
             'I148 wrong record slot')
        tx, _ = self._paid(i)
        if i == 2:
            result, book, _, blind_sha = a.app._history[i]
            need(tuple(tx) == ('paid','settlement','settle_order','final')
                 and tx['final'].original == result.evidence and
                 book is blind_sha is None and result.page.terminal
                 and not result.page.windows and not result.page.vectors
                 and a.app._phase == a.h.state == 'closed'
                 and len(self.reviews) == len(self.refs) == self.math.index ==
                 self.blind.index == 2, 'I148 nonempty or unclosed terminal')
        else:
            moving = self.reviews[i].occurrence is not None
            need(('early_stop' in tx) is (not moving) and
                 len(self.refs) == i+int(moving), 'I148 missing stop or reservation')
        saved = self.outside.peer.record(i,key,raw)
        need(saved is True, 'I148 missing T128 record')
        self.records.append(key)
        return saved

    def retired(self, e, i, paid_id, measured_id, record_sha, seal, page_id, tail, done):
        need(e is self.arm.e and i == self.outside.retired == len(self.records)-1 and
             self.records[i] == record_sha, 'I148 retirement order')
        ack = self.external.retired(e,i,paid_id,measured_id,record_sha,seal,page_id,tail,done)
        need(ack is True, 'I148 independent rights retirement missing')
        saved = self.outside.peer.retire(i,record_sha,page_id,tail,done)
        need(saved is True, 'I148 missing T128 retirement')
        self.outside.retired += 1
        return saved


def drive148(*, link, out, guard, scope106, epoch, start_limits, profile,
             grant_sha, allocation, source, registration, authority,
             blind_channel, math_channel, receiver, service):
    """One new cold root only. Original drive115 guards and _Arm machinery.
    The supervisor owns independent failure retention, STOP and physical hold.
    """
    s, e, n = scope106, epoch, link.native
    H.validate_epoch(e)
    guard()
    need(type(s) is H.P.Scope106 and type(link) is H.W.Link56 and n.guard is guard
         and n.limit == e.wall == s.wall_ns and link.run_id == e.run == s.run
         and link.parent == H.initial(e.run) and n.index == link.i == link.gear == 0
         and tuple(n.initial) == tuple(n.model) == link.last == H.ROOT and
         not (link.failed or n.closed or n.failed or hasattr(n,'remote') or hasattr(n,'host113'))
         and H.pin(s.startup) != H.PROFILE and type(profile) is bytes
         and sha256(profile).hexdigest() == H.PROFILE and type(allocation) is int
         and 1 <= allocation <= 58081 and isinstance(out,Path) and out.is_absolute()
         and out.resolve(strict=True) == out and out.is_dir(), 'not a pristine new Indoor root')
    scope = dict(run=e.run,arm=e.arm,source=H.name(source),registration=H.pin(registration),
                 plan_sha256=e.plan)
    need(H.P is H.J.D.P and H.Host113 is H.J.Host113 and
         sha256(Path(H.P.__file__).read_bytes()).hexdigest() == H.FEED and
         sha256(Path(H.J.__file__).read_bytes()).hexdigest() == H.JOIN,
         'wrong feed or duplicate handoff')
    owner = _Owner(authority,blind_channel,math_channel,receiver,service,guard)
    need(owner.prelocked(H.SOURCE,e,start_limits,s,H.pin(grant_sha),allocation,H.PROFILE,
                         scope.copy(),link,out,guard) is True,'independent root required')
    arm = H._Arm(link,out,guard,owner,s,e,start_limits,profile,grant_sha,allocation,scope)
    owner.arm = arm  # local access only. No second open, replay or altered P115 source.
    try:
        result = H.B.run(link,arm.make,s.startup,guard,arm.save,out,ground_z_m=H.W.Z)
        return arm.finish(result)
    except BaseException:
        arm.phase = 'failed'
        raise
