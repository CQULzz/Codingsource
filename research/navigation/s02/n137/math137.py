"""N137/1. One score-consumer per arm, with a private blind reconstruction.
Only literal math crosses out. No I/O, grants, Page, score request or issuer.
"""
from fractions import Fraction
from math import hypot, isfinite

T = 100_000_000
H = 3*T


def need(ok, msg):
    if not ok:
        raise ValueError('N137 math: '+msg)


def verdict137(C, m, history, body, readers):
    # The risk projection is cumulative. Current low precedes history in C.tag.
    errors, prior, gates, denied = [], [], [], []
    need(body and tuple(sorted(set(body))) == body, 'uncanonical sweep')
    for q in body:
        value = C.source(q, m.low, m.veto, m.direct)
        if value == 'prior_only':
            prior.append(q)
        elif value != 'direct':
            errors.append((q, value))
    for k in readers:
        value = C.tag(k, m.low, m.direct, m.veto, history, m.scorable, m.scores)
        gates.append((k, value))
        if value not in ('input_pass', 'prior_direction'):
            denied.append((k, value))
    hard = any(v in ('veto', 'input_low', 'latched_low') for _,v in errors+denied)
    status = 'rejected' if hard else 'unknown' if errors or denied else 'supported'
    return status, tuple(errors), tuple(denied), tuple(prior), tuple(gates)


def aliases137(D, A, begin, r):
    # A110 rates on the actual increments, not d/total_price. Only the first
    # 100 ms is grouped. A diagnostic failure may never discard an occurrence.
    p = r.packets[0]
    left, law = 0, []
    for t, d, a in p.effective:
        need(type(t) is int and left < t <= T, 'head offsets')
        v = (Fraction(d)/(t-left), Fraction(a)/(t-left))
        if law and law[-1][1:] == v:
            law[-1] = (t, *v)
        else:
            law.append((t, *v))
        left = t
    need(left == T and p.end_ns == T, 'short or missing head')
    try:
        check = A._prepare((begin, r.cost_ns, dict(p._asdict())))
    except (ValueError, TypeError, KeyError, OverflowError, IndexError):
        check = None
    if check is not None:
        need(check['law'] == tuple(law), 'head law drift')
    return (D.wire(p.parts), D.wire(p.effective), tuple(law),
            D.wire((p.effective, p.cut, p.pad_ns))), check is not None


class Offer137:
    """A failed invocation poisons this instance. Never pass a pre-score enumerator."""
    def __init__(self, D, C, S, G, R, B, I, A, *, pulse):
        need(D.T == C.T == S.DT == A.T == T and callable(pulse), 'clock or guard')
        self.D, self.C, self.S, self.A, self.pulse = D, C, S, A, pulse
        self.blind = D.Enumerator125(C, S, G, R, B, I, pulse=pulse)
        self.prev = None
        self.slot = 0

    def offer(self, run, root, end_ns, low, direct, unvisited, visited, veto,
              risk, scorable, scores):
        i, self.slot = self.slot, -1
        D, C, S, prev = self.D, self.C, self.S, self.prev
        self.pulse()
        need(i in (0, 1) and type(end_ns) is int and end_ns == (i+1)*T
             and self.blind.i == i and (prev is None) == (i == 0), 'wrong or spent slot')
        need(type(run) is str and run and type(root) is tuple and len(root) == 4
             and all(type(z) is float and isfinite(z) for z in root[:3])
             and type(root[3]) is int and root[3] in (-1,0,1), 'measured pose and gear')
        C.xy(low)
        layers = (direct, unvisited, visited, veto, risk, scorable)
        need(all(type(x) is frozenset for x in layers)
             and unvisited == direct-visited-veto and scorable <= direct
             and not direct & veto, 'layer projection')
        history = frozenset() if prev is None else prev.risk
        if prev is None:
            need(root == (0.,0.,0.,0) and low == (-120,-120), 'not first scan')
        else:
            need(prev.run_id == run and prev.end_ns+T == end_ns
                 and prev.visited <= visited and prev.veto <= veto, 'broken chronology')
        # No page.risk, vector, current key list or current payment in the
        # reconstruction. This is the original bounded enumeration, not a repair.
        b0 = D.Blind125(run, i, self.blind.previous, root, end_ns, low,
                        *(D.ordered(x) for x in
                          (direct,unvisited,visited,veto,history,scorable)))
        book = self.blind.collect(b0)
        parent = self.blind.parent
        need(book.blind_sha == D.pin(b0) and parent.token == book.math_token
             and book.math_token == D.math_identity(b0, parent.center, book.math_parent)
             and self.blind.owners[-1][-1] is book, 'unbound replay')
        whole = D.wire(book)
        order = C.order(book.mandatory, tuple(x.readers for x in book.paths),
                        scorable, 58081, False)
        # Only after the entire score-blind shadow has been formed.
        pairs = tuple(scores.items())
        values = dict(pairs)
        need(order == (book.keys, book.windows) and tuple(values.items()) == pairs
             and tuple(values) == book.windows and risk == history | C.low_bits(values),
             'missing, extra, reordered or mixed score')
        m = S.material(run, root, end_ns, low, *layers, values, previous=prev)
        need((m.i,m.root,m.low,m.direct,m.unvisited,m.visited,m.veto,m.risk,m.scorable)
             == (i,root,low,*layers) and m.center == (0.,0.) and
             m.parent == (None if prev is None else prev.token)
             and D.wire(tuple(m.scores.items())) == D.wire(pairs), 'material drift')
        # This binds the post-score math input, never a real arm identity.
        stamp = D.pin((run, root, end_ns, low, *(D.ordered(s) for s in layers), pairs))
        for (sid, q), lo, hi, work in book.services:
            need(q in m.unvisited and q in m.direct and
                 hypot(.04*q[0]-root[0], .04*q[1]-root[1]) > S.RADIUS,
                 'foreign probe')
        stop = verdict137(C, m, history, book.stop, ())
        heads, rows, first, full = {}, [], {}, {}
        group = ({}, {}, {}, {})
        expected = tuple((r.index,n) for r in book.rows if r.packets
                         for n in (len(r.packets), *range(1,len(r.packets))))
        for pos, ((j,n), x) in enumerate(zip(expected, book.paths, strict=True)):
            if pos % 8 == 0:
                self.pulse()
            r = book.rows[j]
            need((x.position,x.source_index,x.count) == (pos,j,n)
                 and x.whole_ns == r.cost_ns and x.packed_ns == r.paid_ns
                 and x.offer_ns == T*n and x.service == r.service and x.route == r.route,
                 'cut order or price')
            if j not in heads:
                features, valid = aliases137(D, self.A, end_ns, r)
                heads[j] = (tuple(tab.setdefault(v,pos) for tab,v in
                                  zip(group,features,strict=True)), valid)
            v = verdict137(C, m, history, x.body, x.readers)
            if n == 1:
                first[j] = v[0]
            if n == len(r.packets):
                full[j] = v[0]
            rows.append((x, v[0], tuple(dict.fromkeys(a for _,a in v[1]+v[2])), D.pin(v)))
        report, eligible, station, prescreen = [], [], [], []
        for x,status,reasons,vpin in rows:
            p, j = x.position, x.source_index
            due = end_ns+x.offer_ns <= H
            ok = due and (stop[0],status,first[j]) == ('supported',)*3
            if ok:
                eligible.append(p)
                if full[j] == 'supported':
                    prescreen.append(p)
                if x.kind == 'full':
                    station.append(p)
            report.append((p,j,x.count,x.kind,x.whole_ns,x.packed_ns,x.offer_ns,due,
                           status,first[j],reasons,vpin,*heads[j],ok))
        # Fixed original order for wiring only; there is no acquisition objective.
        suggest = eligible[0] if eligible and stop[0]=='supported' else None
        summary = D.wire(('N137/1',i,stamp,stop,report,eligible,station,prescreen,suggest))
        self.pulse()
        answer = len(whole).to_bytes(8,'big') + whole + summary
        self.prev = m
        self.slot = 1 if i==0 and suggest is not None else -1
        return answer
