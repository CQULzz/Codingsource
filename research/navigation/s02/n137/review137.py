"""N137/1. Read-only, trusted comparison side. No import of the proposer,
no planner search, authorization, issuer, evidence creation or file access.
Requires originals independently held BEFORE scoring, not supplied by the math side.
"""
from hashlib import sha256
from fractions import Fraction
from math import hypot
from typing import NamedTuple
import json

T = 100_000_000


def require(ok, why):
    if not ok:
        raise ValueError('N137 compare: '+why)


def arrays(v):
    if type(v) is list:
        return tuple(arrays(x) for x in v)
    require(type(v) in (float,int,str,type(None)), 'chart value')
    return v


def trace137(D,S,b,r,root):
    # Rebuild plans from original controls, never the claimed checks or the chooser.
    raw = json.loads(r.chart)
    require(type(raw) is dict and set(raw) <= {'entry','lead','words'}
            and D.wire(raw) == r.chart.encode('ascii'), 'chart encoding')
    chart = {k:arrays(v) for k,v in raw.items()}
    t = S.B.trace(b.math_token,r.route,'paid',root,r.controls,**chart)
    require(sha256(repr(t).encode()).hexdigest() == r.trace_sha and
            t['issued'] is t['authorized'] is False and t['root'] == root and
            t['controls'] == r.controls and t['level'] == 'paid' and
            t['route_id'] == r.route and t['token'] == b.math_token and
            t['cost_ns'] == r.cost_ns == sum(map(S.P.time_ns,r.controls)) and
            t['paid_ns'] == r.paid_ns == len(r.packets)*T == ((r.cost_ns+T-1)//T)*T,
            'cold source or price')
    packets = tuple(D.Packet125(*(p[k] for k in D.Packet125._fields)) for p in t['packets'])
    require(D.wire((t['end'],t['end_state'],packets,t['checks'])) ==
            D.wire((r.end,r.end_state,r.packets,r.checks)), 'trace literal')
    if packets:
        require(all(S.P.hits(q,S.V.physical(r.goal))
                    for q in (t['end'],packets[-1].cut,packets[-1].nav_cut)),
                'source misses station')
    return t


def cuts137(C,D,S,t,r,left,root_cells):
    # First the complete word. Never infer prefix authorization from the suffix.
    size = len(t['packets'])
    if not size:
        return
    for off,n in enumerate((size,*range(1,size))):
        full = n == size
        suffix,kind = (('', 'full') if full else ('.stop','packet_stop') if n==1
                       else ('.stop.'+str(n),'prefix_stop'))
        body, keys, roots, stops = set(), [], [], []
        for name,seg,index,until,foot,ordered in t['checks']:
            if not full and name not in ('root_stop','entry_stop') and (
                    until is None or until > n*T):
                continue
            body.update(foot)
            if name == 'root_stop':
                roots.append(tuple(sorted(foot)))
            if name == 'wire_stop' and until == n*T:
                stops.append(tuple(sorted(foot)))
            for k in ordered:
                body.update((k[:2], C.centre(k)))
                keys.append(k)
        p = t['packets'][n-1]
        last = tuple(sorted(S.P.geometry((0.,0.),p['nav_cut'],(0.,0.))[0]))
        require(roots == [root_cells] and stops == [last] and last and
                p['end_ns'] == n*T and set(last) <= body, 'no independent stop')
        yield D.Cut125(left+off,r.index,r.route,r.route+suffix,r.service,n,kind,
                       t['cost_ns'],t['paid_ns'],n*T,p['cut'],p['nav_cut'],
                       last,tuple(sorted(body)),tuple(keys))


def groups137(D,A,begin,r,tables,pos):
    # Compare exactly reduced, piecewise constant rates. Do not quotient by yaw
    # or merge two source records even when these four group numbers coincide.
    p = r.packets[0]
    last, spans = 0, []
    for u,d,w in p.effective:
        dt = u-last
        require(dt > 0, 'head clock')
        last = u
        pair = Fraction(d)/dt, Fraction(w)/dt
        if spans and pair == spans[-1][0]:
            spans[-1] = pair,u
        else:
            spans.append((pair,u))
    require(last == T, 'unpaid head')
    try:
        a = A._prepare((begin,r.cost_ns,p._asdict()))
    except (ValueError,TypeError,KeyError,OverflowError,IndexError):
        a = None
    if a is not None:
        require(tuple((v,*q) for q,v in spans) == a['law'], 'alias drift')
    features = D.wire(p.parts), D.wire(p.effective), tuple(spans), D.wire(
        (p.effective,p.cut,p.pad_ns))
    return tuple(tab.setdefault(key,pos) for tab,key in zip(tables,features,strict=True)), a is not None


def diagnostic137(C,m,page,uid,z,v,root_status,now):
    before = tuple((k,C.tag(k,m.low,m.direct,m.veto,m.history,m.scorable,{}))
                   for k in z.readers)
    no = any(tag in ('veto','latched_low') for _,tag in before+v[1])
    pending = bool(v[1]) or any(tag != 'prior_direction' for _,tag in before)
    pre = 'rejected' if no else 'unknown' if pending else 'supported'
    changes = tuple((k,x,y) for (k,x),(_,y) in zip(before,v[4],strict=True) if x!=y)
    used = set(z.readers)
    new = tuple(sorted(used & page.new_low))
    old = tuple(sorted(used & m.history))
    end = now+z.offer_ns
    due = end <= 3*T
    only = bool(new and due and root_status=='supported' and not v[1] and
                all(k in page.new_low and k not in m.history for k,_ in v[2]) and
                all(m.support(C.centre(k)) in ('direct','prior_only') for k in new))
    return (uid,z.position,z.whole_ns,z.packed_ns,z.offer_ns,end,due,pre,
            v[0],changes,new,old,only)


class Matched137(NamedTuple):
    # Private correspondence, not a Review115, preflight, or payment.
    rows: tuple
    eligible_positions: tuple
    station: tuple
    full_prescreen: tuple
    suggested_position: object
    suggested_occurrence: object
    source_index: object
    first_packet: object


class Match137:
    def __init__(self,D,C,S,A,*,pulse):
        require(D.T == C.T == S.DT == A.T == T and callable(pulse), 'dependency')
        self.D,self.C,self.S,self.A,self.pulse = D,C,S,A,pulse
        self.next = 0
        self.prev = None
        self.used = set()

    def _chronology(self,i,m,a,prior):
        # The host authenticates the seven fields, the measured receipt AND
        # its physical comparison. Equal poses alone are never proof of payment.
        if i == 0:
            require(self.prev is prior is None and not m.history and
                    m.root == (0.,0.,0.,0) and m.low == (-120,-120), 'origin')
            return None,None
        require(type(prior) is tuple and len(prior)==3 and self.prev is not None,
                'no prior selection records')
        old,old_id,old_first,blind_sha,math_token,old_evidence = self.prev
        rv,preflight,paid_selection = prior
        C,D = self.C,self.D
        require(rv.index==0 and rv.material==old.material.token and rv.token==old.token and
                rv.stream==old.material.binding[2] and rv.evidence==old_evidence and
                rv.occurrence==old_id and old_id is not None and rv.reason is None and
                rv.first_sha==D.pin([old_first.parts,old_first.effective,old_first.cut]) and
                type(rv.at_ns) is int and rv.at_ns < rv.expires and
                type(paid_selection) is tuple and len(paid_selection)==7 and
                D.wire(paid_selection)==D.wire((C.pin(rv.nav),old.token,old_evidence,
                    C.pin(rv.permit),old_id,rv.at_ns,C.pin(preflight))),
                'different committed occurrence, staleness or no preflight')
        require(a[0][2]==old.material.binding[0][2] and a[0][4]==old.material.binding[0][4]
                and a[2]!=old.material.binding[2]
                and m.history==old.risk and old.material.visited<=m.visited
                and old.material.veto<=m.veto and m.token!=old.material.token
                and D.wire(m.root)==D.wire(old_first.cut), 'new root, gear or parent')
        return blind_sha,math_token

    def compare(self,i,evidence,choice,*,book,result,originals,receipt,payment_ref,prior=None):
        slot,self.next = self.next,-1
        D,C,S = self.D,self.C,self.S
        self.pulse()
        require(type(i) is int and i==slot and i in (0,1) and type(choice) is bytes
                and type(book) is D.Inventory125 and type(originals) is tuple
                and len(originals)==6 and C.pin(evidence)==result.evidence, 'slot or evidence')
        page = result.page
        require(type(page) is C.Page and page.terminal is False and
                type(page.material) is C.Material, 'non-current schema')
        m = page.material
        a = m.binding
        now = (i+1)*T
        require(len(a)==16 and a[1]==i and a[6][:3]==(i,i*T,now) and
                m.prior==S.prior.zone((0.,0.),m.low,(241,241)) and
                m.root==(*a[9],a[10]) and m.direct==m.measured-m.veto and
                m.unvisited==m.direct-m.visited-m.veto and m.scorable==m.direct&m.context
                and m.material_ready_ns<=page.published_ns<=result.qualified_ns,
                'projection inconsistency')
        parent,math_parent = self._chronology(i,m,a,prior)
        if i:
            require(page.token!=self.prev[0].token and evidence!=self.prev[5],
                    'reused publication or qualification')
        anchor,original,services,sources,ids,ref = originals
        require(type(original) is bytes and type(anchor) is tuple and
                all(type(x) is tuple for x in (services,sources,ids)) and
                (len(services),len(sources),len(ids))==
                (len(book.services),len(book.rows),len(book.paths)), 'missing provenance')
        require(anchor==(a[13],m.token,book.math_token,book.enumeration_sha,
                         a[2],a[7],receipt,a[5],payment_ref), 'other source or payment')
        for key in (*anchor,page.token,page.receipt,evidence):
            C.pin(key)
        for key in (*services,*sources,*ids,ref):
            require(C.pin(key) not in self.used,'reused original')
            self.used.add(key)
        width = len(original)
        require(width>0 and original==D.wire(book) and len(choice)>width+8 and
                int.from_bytes(choice[:8],'big')==width and choice[8:8+width]==original,
                'math shadow differs from independently retained whole book')
        blind = D.Blind125(a[0][2],i,parent,m.root,now,m.low,
                           *(D.ordered(x) for x in (m.direct,m.unvisited,m.visited,
                                                     m.veto,m.history,m.scorable)))
        require(book.blind_sha==D.pin(blind) and book.math_parent==math_parent and
                book.math_token==D.math_identity(blind,(0.,0.),math_parent)
                and book.math_token!=m.token and len(book.services)<=8,'blind origin')
        keys,wins = C.order(book.mandatory,tuple(x.readers for x in book.paths),
                            m.scorable,58081,False)
        require(keys==book.keys==page.readers and wins==book.windows==page.windows
                and wins==tuple(page.vectors) and page.risk==m.history|C.low_bits(page.vectors)
                and page.new_low==page.risk-m.history, 'order or latch')
        expected_keys = tuple((k,C.centre(k),page.vectors[k[:2]][k[2]]
                               if k[:2] in page.vectors else None,C.status(page,k)) for k in keys)
        require(D.wire(expected_keys)==D.wire(result.keys),'key verdicts')
        stamp = D.pin((a[0][2],m.root,now,m.low,*(D.ordered(s) for s in
            (m.direct,m.unvisited,m.visited,m.veto,page.risk,m.scorable)),
            tuple(page.vectors.items())))
        root = tuple(sorted(S.P.geometry((0.,0.),m.root,(0.,0.))[0]))
        stop = C.segment119(page,frozenset(root),())
        require(root==book.stop and stop==result.stop and stop[0]=='supported','root hold')
        left = 0
        for k,((sid,q),start,end,work) in enumerate(book.services):
            require(sid=='s'+str(k) and left==start<=end<=len(book.rows)
                    and type(work) is int and 0<=work<=3000 and q in m.unvisited
                    and hypot(q[0]*.04-m.root[0],q[1]*.04-m.root[1])>S.RADIUS
                    and all(row.service==sid and row.goal==S.V.goal4(q)
                            for row in book.rows[start:end]), 'service provenance')
            left=end
        require(left==len(book.rows) and
                len(ids)==len(result.words)==len(result.diagnostics),'row coverage')
        tables = ({},{},{},{})
        reports,links,eligible,station,prescreen = [],[],[],[],[]
        for j,r in enumerate(book.rows):
            self.pulse()
            require(type(r) is D.Source125 and type(r.index) is int and r.index==j,
                    'foreign source')
            trace = trace137(D,S,book,r,m.root)
            if not r.packets:
                continue
            base = len(reports)
            aliases,verified = groups137(D,self.A,now,r,tables,base)
            # Source-local reconstruction is independent of the producer's prefix filter.
            seq = tuple(cuts137(C,D,S,trace,r,base,root))
            require(len(seq)==len(r.packets),'prefix count')
            full_ok = head_status = None
            pending = []
            for z in seq:
                p = z.position
                if p%8==0:
                    self.pulse()
                require(p<len(ids) and D.wire(z)==D.wire(book.paths[p]),'physical cut mismatch')
                v = C.segment119(page,frozenset(z.body),z.readers)
                expected = diagnostic137(C,m,page,ids[p],z,v,stop[0],now)
                require(D.wire(result.words[p])==D.wire((ids[p],v)) and
                        D.wire(result.diagnostics[p])==D.wire(expected),'verdict or source drift')
                if z.kind=='full':
                    full_ok = v[0]=='supported'
                if z.count==1:
                    head_status = v[0]
                causes = tuple(dict.fromkeys(reason for _,reason in v[1]+v[2]))
                pending.append((z,v[0],causes,D.pin(v)))
            require(head_status is not None and full_ok is not None,'no original head')
            for z,status,causes,seal in pending:
                p=z.position
                due = now+z.count*T<=3*T
                good = due and status==head_status=='supported'
                if good:
                    eligible.append(p)
                    if full_ok:
                        prescreen.append(p)
                    if z.kind=='full':
                        station.append(p)
                reports.append((p,j,z.count,z.kind,r.cost_ns,r.paid_ns,z.offer_ns,due,
                                status,head_status,causes,seal,aliases,verified,good))
                links.append((p,ids[p],sources[j],z.service,z.route,z.uid,j,z.count,good))
        require(len(reports)==len(ids) and tuple(ids[p] for p in eligible)==result.eligible,
                'not exactly the original eligible sequence')
        pick = eligible[0] if eligible else None
        expected = D.wire(('N137/1',i,stamp,stop,reports,eligible,station,prescreen,pick))
        require(choice[8+width:]==expected,'different menu, cause, price, alias or suggestion')
        self.pulse()
        selected = src = packet = None
        if pick is not None:
            selected = ids[pick]
            src = book.paths[pick].source_index
            packet = book.rows[src].packets[0]
            require(any(d or w for _,d,w in packet.effective),'idle head')
            if i==0:
                self.prev = page,selected,packet,book.blind_sha,book.math_token,evidence
                self.next = 1
        return Matched137(tuple(links),tuple(eligible),tuple(station),tuple(prescreen),
                          pick,selected,src,packet)
