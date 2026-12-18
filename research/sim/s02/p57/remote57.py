"""One-shot trusted reservation protocol. No local geometry or implicit permit."""
from research.sim.s02.p56.port56 import need,digest,T,REST,_match
from research.sim.s02.p57.geometry57 import pose,sha,canonical
from time import monotonic_ns as now

class Remote57:
    def __init__(self,link):
        self.link=link;self.n=0;self.state='ready'
    def audit(self):
        return dict(confirmed=self.n,state=self.state,geometry='private_sim_only')
    def preflight(self,i,parts,*,start,gear,parent_sha256,permit_sha256):
        old,self.state=self.state,'fault'
        link=self.link
        need(old=='ready' and type(i) is int and self.n==link.native.index==i<3 and
             link.i==i and not link.failed and type(gear) is int and gear==link.gear and
             link.parent==parent_sha256,'not the active pose/parent')
        _match(pose(start),link.last)
        raw=canonical(parts)
        need((i==0 and raw==REST and permit_sha256 is None) or
             (i>0 and sha(permit_sha256) and any(l or b for t,l,b in raw)),'permit binding')
        ch=link.native.ch
        link.native.guard()
        ch.send('reserve',i,dict(parts=raw,permit=permit_sha256,parent=link.parent))
        _,nonce,extra=ch.receive({'reserved'},i)
        need(not extra and nonce==digest([link.run_id,link.parent,i,raw,permit_sha256]),'reservation')
        self.nonce=nonce;self.raw=raw;self.permit=permit_sha256
        self.state='reserved'
        return True
    def consume(self,i,parts,permit,deadline):
        old,self.state=self.state,'fault'
        need(old=='reserved' and self.n==i and self.raw==canonical(parts) and self.permit==permit and
             type(deadline) is int and now()<deadline,'changed or expired')
        self.state='issued'
        return dict(nonce=self.nonce,deadline=deadline)
    def commit(self,i,parts,*,end,gear,stream_sha256):
        old,self.state=self.state,'fault'
        link=self.link
        need(old=='issued' and type(i) is int and self.n==i and link.i==i+1 and not link.failed and
             self.raw==canonical(parts) and type(gear) is int and gear==link.gear and
             link.native.note['stream']==stream_sha256==link.parent,'receipt not attested')
        _match(pose(end),link.last)
        self.n+=1
        self.state='ready' if self.n<3 else 'horizon'
