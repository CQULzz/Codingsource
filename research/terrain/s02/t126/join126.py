"""Prospective application splice. No launcher, transport, signer or device probe.
Use only with the exact ORIGINAL Feed106 and a separately bound Host113 upstream.
"""
from time import monotonic_ns
from research.sim.s02.p113.host113 import Host113
from ..t125 import driver125 as D

INPUT = "447d6b915ed00c3d9364bca16a1a1d5c7247304d73e9f77d72689376294b8e4d"
need = D.need


class _Custody126(D.Custody125):
    def _at(self, i, phase):
        host = self.host
        need(self.link.native.host113 is host and host.l is self.link
             and host.s is self.s and host.i == i and host.phase == phase
             and monotonic_ns() < min(self.limit, host.persist), "T126 stale host")
        return host

    def begin121(self, *args):
        s = super().begin121(*args)
        host = self._at(0, "review")
        self.join_ref = self.ack("join126", (INPUT, self.admission, self.scope,
                                 host.parent, host.mac, host.persist))
        self._at(0, "review")
        return s

    def paid(self, s, source, prev, f, receipt, order):
        host = self._at(self.index, "intake")
        need(self.cur.active[0] is f and self.feed.phase == "busy"
             and host.parent == f.stream_sha256 and monotonic_ns() < host.limit,
             "T126 missing measured slot")
        payment = super().paid(s, source, prev, f, receipt, order)
        need(host.intake(s, source, prev, f, receipt, order, payment) is payment
             and host.limit == self.deadline, "T126 unequal intake or limit")
        self.joined = self.ack("intake126", (self.join_ref, self.index, self.paid_ref,
            host.reservation, host.mac, host.parent, source, payment, host.limit, self.limit))
        self._at(self.index, "mapping")
        return payment

    def applied(self, s, batch, paid, out):
        host = self._at(self.index, "mapping")
        need(host.source == batch.source and host.limit == self.deadline
             and self.feed.phase == "busy" and super().applied(s, batch, paid, out) is True,
             "T126 incomplete map")
        host.applied(out, self.deadline)
        phase = "terminal" if self.index == 2 else "review"
        self._at(self.index + 1, phase)
        self.ack("mapped126", (self.joined, self.applied_ref, self.index,
            host.source, host.version, host.state, host.when, self.deadline, self.limit))
        self._at(self.index + 1, phase)
        return True


def open126(*, scope106, grant_sha, allocation, profile, link, current, outside):
    """One cold application, before initial reserve. No P106 or Host113 construction."""
    P = D.P
    need(type(link) is P.W.Link56 and link.run_id == scope106.run and link.i == 0
         and link.parent == P.initial(scope106.run) and current.active is None
         and current.profile == scope106.startup, "T126 unused native session required")
    h = _Custody126(scope106, grant_sha, allocation, outside, link, current)
    h.host = link.native.host113
    try:
        need(type(h.host) is Host113 and h.host.parent == link.parent
             and h.host.mac == link.native.ch.prev.hex(), "T126 wrong initial owner")
        h._at(0, "review")
        h.arm = D.T.open121(scope106=scope106, grant_sha=grant_sha,
                            allocation=allocation, source_root=D.ROOT,
                            profile=profile, custody=h, device=0)
        h.feed = h.arm.bind(link=link, current=current, evidence=h)
        need(h.state == "bound" and h.feed is h.arm.feed, "T126 multiple maps")
        h._at(0, "review")
        return D._Owner(h)
    except BaseException:
        h.state = "failed"
        raise
