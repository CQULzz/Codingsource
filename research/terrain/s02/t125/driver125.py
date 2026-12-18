"""Private one-arm adapter. No CLI, opener for devices, grant or motion issuer."""
from typing import NamedTuple
from time import monotonic_ns as clock
from ..t122.driver122 import ROOT
from .blind125 import ordered
from .custody125 import Custody125,C,P,T,exact,need
from .ledger125 import projection, changes


class Qualification125(NamedTuple):
    page: C.Page
    stop: tuple
    keys: tuple
    words: tuple
    eligible: tuple          # terrain + cutoff only, never an authority
    diagnostics: tuple
    first_batch: object
    debit_ref: object
    evidence: str
    qualified_ns: int


def open125(*,scope106,grant_sha,allocation,profile,link,current,outside):
    h=Custody125(scope106,grant_sha,allocation,outside,link,current)
    try:
        need(type(link) is P.W.Link56 and link.run_id==scope106.run and
             link.i==0 and link.parent==P.initial(scope106.run) and current.active is None
             and current.profile==scope106.startup,'not an unused session')
        h.arm=T.open121(scope106=scope106,grant_sha=grant_sha,allocation=allocation,
                       source_root=ROOT,profile=profile,custody=h,device=0)
        h.feed=h.arm.bind(link=link,current=current,evidence=h)
        need(h.state=='bound' and h.feed is h.arm.feed,'multiple maps')
        return _Owner(h)
    except BaseException:
        h.state='failed'
        raise


def stop_only(m,body):
    cells=tuple((q,m.support(q)) for q in sorted(body))
    err=tuple((q,v) for q,v in cells if v not in ('direct','prior_only'))
    tag='rejected' if any(v=='veto' for _,v in err) else 'unknown' if err else 'supported'
    return tag,err,(),tuple(q for q,v in cells if v=='prior_only'),()


def qualify(h,page,inventory,keys):
    """Compare identical current readers with the no-current-scores case.
    No hypothetical scores. Distinct checks for physical veto, prior, and both low bits.
    """
    m=h.m
    stop=stop_only(m,h.book.stop_body)
    if page.terminal:
        need(not keys and not page.readers and not page.windows and not page.vectors
             and not page.new_low and not page.removed_pass and not page.retained_pass
             and page.risk==m.history and not inventory,'nonempty terminal')
        return stop,(),(),()
    need(stop==C.segment119(page,h.book.stop_body,()),'stop difference')
    results=[];details=[];eligible=[];first={}
    for w,z in zip(h.book.paths,inventory.paths,strict=True):
        verdict=C.segment119(page,w.body,w.readers)
        end=h.frame.end_ns+z.offer_ns
        due=end<=3*C.T
        pre=tuple((k,C.tag(k,m.low,m.direct,m.veto,m.history,m.scorable,{})) for k in w.readers)
        before=('rejected' if any(x=='veto' for _,x in verdict[1]) or
                any(x in ('veto','latched_low') for _,x in pre) else
                'unknown' if verdict[1] or any(x!='prior_direction' for _,x in pre)
                else 'supported')
        changed=tuple((k,a,b) for (k,a),(kk,b) in zip(pre,verdict[4],strict=True) if a!=b)
        # Distinct by absolute key for reporting; per-occurrence repetition stays in verdict.
        low=ordered(set(w.readers)&page.new_low)
        latched=ordered(set(w.readers)&m.history)
        others=tuple((k,v) for k,v in verdict[2] if k not in page.new_low or k in m.history)
        only_new_low=bool(low and due and stop[0]=='supported' and not verdict[1] and
                          not others and all(m.support(C.centre(k)) in ('direct','prior_only')
                                             for k in low))
        results.append((w.occurrence,verdict))
        if z.count==1:
            need(z.source_index not in first,'duplicate first cut')
            first[z.source_index]=verdict[0]=='supported'
        details.append((w.occurrence,z.position,z.whole_ns,z.packed_ns,z.offer_ns,
                        end,due,before,verdict[0],changed,low,latched,only_new_low))
    for (uid,verdict),z,detail in zip(results,inventory.paths,details,strict=True):
        if stop[0]=='supported' and detail[6] and verdict[0]=='supported' and first[z.source_index]:
            eligible.append(uid)
    return stop,tuple(results),tuple(eligible),tuple(details)


class _Owner:
    def __init__(self,owner):
        self._h=owner
        self._phase='bound'
        self._history=[]

    def _take(self,*allowed):
        old,self._phase=self._phase,'failed'
        need(old in allowed and self._h.state==old,'retired, failed or already consumed')
        return self._h

    def ingest(self,frame,*,receipt,order):
        h=self._take('bound','qualified','projected')
        try:
            h.index=len(self._history)
            if h.index:
                h.old_result,h.old_inventory,h.old_map,h.blind_parent=self._history[-1]
                h.old=h.old_result.page
                h.math_parent=h.old_inventory.math_token
            h.begin_frame(frame,receipt,order)
            out,deadline=h.feed.append(frame,receipt=receipt,order=order)
            m=h.arm.material121(out,deadline_ns=deadline)
            h.confirm(out,m)
            h.arm._active(h.index)
            if h.index==2:
                self._phase='material'
                return None
            if not h.index:h.first_center=m.root[:2]
            h.blind=projection(m,h.blind_parent)
            h.blind_ref=h.ack('blind',(h.material_ref,h.blind,h.math_parent))
            h.arm._active(h.index)
            self._phase='material'
            return h.blind
        except BaseException:
            h.state='failed'
            raise

    def publish(self,book):
        return self._publish(book,False)

    def settle(self):
        return self._publish(None,True)

    def _publish(self,book,terminal):
        h=self._take('material')
        try:
            need(terminal==(h.index==2)==(book is None),'wrong slot or missing inventory')
            a=h.arm
            a._active(h.index)
            h.prepare(book)
            a._active(h.index)
            j=h.journal
            page=a.publish(h.m,mandatory=h.book.mandatory,words=j.words,
                           enumeration_sha=h.book.enumeration_sha)
            need(h.state=='committed' and h.stage=='delivered' and
                 h.m.material_ready_ns<=page.published_ns<=clock()<h.limit,
                 'not delivered')
            now=h.frame.end_ns
            if not terminal:a._current(page,page.token,now)
            keys=j.final(page)
            stop,paths,eligible,diag=qualify(h,page,book,keys)
            a._active(h.index)
            # Expiring a window is not itself an observed reversal. Count old readers
            # not requested this time separately, even on the terminal settlement.
            dropped=changes(page,h.old)
            ref=h.ack('final' if terminal else 'qualification',
                (h.plan_ref,h.material_ref,j.commit_ref,h.m.token,page.token,j.rid,
                 page.published_ns,now,h.limit,stop,keys,paths,eligible,diag,j.first,
                 j.debit_ref,ordered(page.new_low),ordered(page.risk),ordered(page.lost_support),
                 ordered(page.gained_support),ordered(page.expired_windows),page.removed_pass,
                 page.retained_pass,dropped,h.charges,a.remaining))
            if not terminal:a._current(page,page.token,now)
            else:a._active(2)
            done=clock()
            C.time119(*a.timing[:4],done,h.limit)
            result=Qualification125(page,stop,keys,paths,eligible,diag,j.first,j.debit_ref,ref,done)
            self._history.append((result,book,a.applied,None if terminal else book.blind_sha))
            h.state=self._phase='closed' if terminal else 'qualified'
            return result
        except BaseException:
            h.state='failed'
            raise

    def fields125(self):
        """Optional separate post-score consumer. Does not unlock or feed enumeration."""
        h=self._take('qualified')
        try:
            result=self._history[-1][0];page=result.page
            fields=h.arm.fields125(page,token=page.token,now_ns=h.frame.end_ns)
            need(len(fields)==11 and fields[4:10]==(h.m.direct,h.m.unvisited,h.m.visited,
                 h.m.veto,page.risk,h.m.scorable),'projection layers')
            exact(fields[:4],(h.s.run,h.m.root,h.frame.end_ns,h.m.low),'projection header')
            exact(tuple(fields[10].items()),tuple(page.vectors.items()),'vectors')
            h.ack('projection',(result.evidence,page.token,page.material.token,page.receipt,
                  fields[:4],tuple(ordered(z) for z in fields[4:10]),tuple(fields[10].items())))
            h.arm._current(page,page.token,h.frame.end_ns)
            h.state=self._phase='projected'
            return fields
        except BaseException:
            h.state='failed'
            raise

    def close(self):
        """Explicit early end only. Physical stop, teardown and exit remain external."""
        h=self._take('qualified','projected')
        try:
            h.arm._active(h.index)
            result=self._history[-1][0]
            ref=h.ack('early_stop',(result.evidence,result.page.token,h.charges,
                                    h.arm.remaining,h.index,h.frame.end_ns))
            h.state=self._phase='closed'
            return ref
        except BaseException:
            h.state='failed'
            raise
