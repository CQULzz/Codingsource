"""T122. Private library for a future separately admitted first stationary frame.
No CLI, issuer, sensor, policy, launcher, or permissive fallback.
"""
from time import monotonic_ns as clock
from .book122 import Word122, Book122, First122
from .custody122 import Custody122, Reply122, C, P, T, literal, need

ROOT='/mnt/data/lzz/Orin/workspace/source/home/lzz'

def open122(*,scope106,grant_sha,allocation,profile,link,current,outside):
    """Before first reserve, inside the authenticated, cold P106 owner only."""
    h=Custody122(scope106,grant_sha,allocation,outside,link,current)
    try:
        need(type(link) is P.W.Link56 and link.run_id==scope106.run and
             link.i==0 and link.parent==P.initial(scope106.run) and current.active is None
             and current.profile==scope106.startup,'not unused native session')
        h.arm=T.open121(scope106=scope106,grant_sha=grant_sha,allocation=allocation,
                       source_root=ROOT,profile=profile,custody=h,device=0)
        h.feed=h.arm.bind(link=link,current=current,evidence=h)
        need(h.state=='bound' and h.feed is h.arm.feed,'wrong feed')
        return _First(h)
    except BaseException:
        h.state='failed'
        raise

class _First:
    def __init__(self,holder):
        self._h=holder
        self._phase='bound'

    def _enter(self,previous):
        # Single owner. Call-site exceptions consume this arm, including late settlement.
        old,self._phase=self._phase,'failed'
        need(old==previous and self._h.state==previous,'wrong phase or spent')
        return self._h

    def ingest(self,frame,*,receipt,order):
        h=self._enter('bound')
        try:
            need(type(frame) is P.W.Frame56 and type(frame.i) is int and frame.i==0
                 and h.cur.active is not None and h.cur.active[0] is frame
                 and h.feed.index==0 and h.feed.phase=='open','first committed frame only')
            h.frame=frame;h.originals=literal((frame.metadata(),receipt,order))
            h.state='receiving'
            out,deadline=h.feed.append(frame,receipt=receipt,order=order)
            material=h.arm.material121(out,deadline_ns=deadline)
            h.confirm(out,material)
            h.arm._active(0)
            self._phase='material'
            return material
        except BaseException:
            h.state='failed'
            raise

    def publish(self,complete_book):
        h=self._enter('material')
        try:
            a=h.arm
            a._active(0)
            h.prepare(complete_book)
            j=h.journal;b=h.book
            page=a.publish(h.m,mandatory=b.mandatory,words=j.words,
                           enumeration_sha=b.enumeration_sha)
            need(h.state=='committed' and h.stage=='delivered' and
                 page.published_ns>=h.m.material_ready_ns and
                 page.published_ns<=clock()<h.limit,'late or incomplete publication')
            now=h.frame.end_ns
            a._current(page,page.token,now)
            keys=j.final(page)
            stop=C.segment119(page,b.stop_body,())
            paths=tuple((w.occurrence,C.segment119(page,w.body,w.readers)) for w in b.paths)
            # Preserve even rejected, unselected, and unknown occurrences. A supported
            # word does not waive root stop, other controls, deadline, or external review.
            a._current(page,page.token,now)
            ref=h.ack('qualification',(h.plan_ref,h.material_ref,j.commit_ref,
                   h.m.token,page.token,j.rid,page.published_ns,now,stop,keys,paths,
                   j.first,j.debit_ref,tuple(sorted(page.new_low)),
                   tuple(sorted(page.lost_support)),tuple(sorted(page.gained_support)),
                   tuple(sorted(page.expired_windows)),page.removed_pass,page.retained_pass))
            a._current(page,page.token,now)
            result=First122(page,stop,keys,paths,j.first,j.debit_ref,ref)
            h.state=self._phase='qualified'
            self._result=result
            return result
        except BaseException:
            h.state='failed'
            raise

    def fields125(self):
        """One mathematical handoff, only while the same paused active page is current."""
        h=self._enter('qualified')
        try:
            result=self._result;page=result.page
            fields=h.arm.fields125(page,token=page.token,now_ns=h.frame.end_ns)
            need(len(fields)==11 and fields[:4]==(h.s.run,h.m.root,h.frame.end_ns,h.m.low)
                 and fields[4:10]==(h.m.direct,h.m.unvisited,h.m.visited,h.m.veto,page.risk,
                                    h.m.scorable)
                 and tuple(fields[10].items())==tuple(page.vectors.items()),'projection')
            h.ack('projection',(result.evidence,page.token,page.material.token,
                   page.receipt,fields[:4],tuple(tuple(sorted(z)) for z in fields[4:10]),
                   tuple(fields[10].items())))
            h.arm._current(page,page.token,h.frame.end_ns)
            h.state=self._phase='closed'
            return fields
        except BaseException:
            h.state='failed'
            raise
