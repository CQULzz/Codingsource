"""Read-only replay of map evidence for published real-bag paths. No plan is chosen here."""
from argparse import ArgumentParser
from collections import Counter
from math import dist, isclose
from pathlib import Path
import json
import numpy as np

from archive_second import FROZEN, digest, require, read_frame
from october_replay import OLD, N, primary_status, read, fingerprint
from scout_navigation import engine
from scout_navigation.messages import decode_grid, xytheta, stamp_ns
from scout_navigation.motion import centre, geometry, angle


class Evidence:
    """Use one independent dense array per field, world indexed as [x,y]."""
    def __init__(self,states):
        # Bounds only size the arrays. No observations or decisions are preloaded.
        xy=np.asarray([r['measured_pose'][:2] for r in states])/.04
        self.lo=np.floor(xy.min(0)).astype(int)-122
        shape=tuple(np.ceil(xy.max(0)).astype(int)+123-self.lo)
        require(np.prod(shape)<6_000_000,'unreasonable map span')
        for key in ('hard','veto','history','direct','scored','current_quality','current_hard','fresh'):
            setattr(self,key,np.zeros(shape,bool))
        self.scores=np.full((*shape,8),np.nan,np.float32)
        self.last=np.zeros(shape,np.int32)

    def update(self,n,g,status):
        x,y=np.rint(np.array(g['xy'][:2])/.04).astype(int)-self.lo
        view=np.s_[x-120:x+121,y-120:y+121]
        require(self.last[view].shape==(241,241),'map outside allocation')
        def local(key):
            return g[key][::-1,::-1]
        me,hard,ob,fresh=map(local,['me','hard','ob','fresh'])
        require(np.array_equal(g['ph'],g['me']) and not (hard&~ob).any() and
                not (fresh&~me).any() and not (me&ob).any() and 'expired' not in g,'real masks')
        self.hard[view]|=hard
        self.history[view]|=me
        self.veto[view]=(self.veto[view]&~fresh)|ob|self.hard[view]
        self.direct[view]=me&~self.veto[view]
        self.scored[view]=me&local('v')&~ob
        self.scores[view]=g['s'][:,::-1,::-1].transpose(1,2,0)
        require(np.array_equal(np.isfinite(self.scores[view]),np.broadcast_to(
                self.scored[view][...,None],self.scores[view].shape)),'score locations')
        self.last[view]=n
        self.current_hard[view]=hard
        self.current_quality[view]=ob&~hard
        self.fresh[view]=fresh
        for name,bits in [('direct',self.direct),('veto',self.veto),('scored',self.scored),
                          ('observed_cells',self.history|self.hard),('measured_cells',self.history)]:
            require(status[name]==np.count_nonzero(bits),f'{n} rebuilt {name} differs')

    def indices(self,q):
        i,j=int(q[0]-self.lo[0]),int(q[1]-self.lo[1])
        require(0<=i<self.last.shape[0] and 0<=j<self.last.shape[1],'outside task grid')
        return i,j

    def missing(self,q,n):
        pos=self.indices(q)
        if self.direct[pos]:
            return None
        if self.hard[pos]:
            return 'hard_now' if self.last[pos]==n and self.current_hard[pos] else 'historical_hard'
        if self.veto[pos]:
            return 'quality_now' if self.last[pos]==n and self.current_quality[pos] else 'historical_quality'
        return 'lost_measurement' if self.history[pos] else 'never_measured'

    def assess(self,n,sweep,gates):
        support=sweep|{g[:2] for g in gates}|{centre(g) for g in gates}
        loss=Counter()
        off_crop=fresh=0
        for cell in support:
            reason=self.missing(cell,n)
            if reason:
                loss[reason]+=1
            ij=self.indices(cell)
            if self.last[ij]!=n:
                off_crop+=1
            elif self.fresh[ij]:
                fresh+=1
        blocked=[]
        margins=[]
        old_readers=0
        for x,y,k,z in sorted(gates):
            ij=self.indices((x,y))
            old_readers+=int(self.last[ij]!=n)
            value=float(self.scores[ij][k])
            if np.isfinite(value):
                margins.append(value-z/100.)
            if not np.isfinite(value) or value<z/100.:
                blocked.append(dict(cell=[x,y],direction=k,threshold=z,
                    score=value if np.isfinite(value) else None,last_crop=int(self.last[ij])))
        return dict(sweep_cells=len(sweep),support_cells=len(support),support_off_crop=off_crop,
                    current_fresh=fresh,missing=loss,gates=len(gates),gates_off_crop=old_readers,
                    minimum_scored_margin=min(margins,default=None),failed_gates=blocked,
                    admissible=not loss and not blocked)


def check_path(msg,status,history,n):
    points=[xytheta(p.pose) for p in msg.poses]
    require(len(points)==len(status['word'])+1 and all(p.header.frame_id=='map' and
            stamp_ns(p.header)==status['stamp_ns'] for p in msg.poses),'path stamp or length')
    for q,w in [(points[0],status['measured_pose']), (points[-1],status['target'])]:
        require(dist(q[:2],w[:2])<1.e-8 and abs(angle(q[2]-w[2]))<1.e-8,'path endpoint')
    require(abs(sum(dist(a[:2],b[:2]) for a,b in zip(points,points[1:]))-status['path_m'])<.0000051,
            'path length')
    gates=set()
    sweep=engine.swept_cells(points,status['word'],gates)
    evidence=history.assess(n,sweep,gates)
    margin=evidence['minimum_scored_margin']
    require(evidence['admissible'] and len(sweep)==status['swept_measured_cells']==status['swept_support_cells']
            and len(gates)==status['directional_gates']==status['scored_gates'] and
            ((margin is None and status['gate_margin'] is None) or
             (margin is not None and isclose(margin,status['gate_margin'],abs_tol=1.e-9))),'path evidence mismatch')
    return sweep,gates,evidence


def audit(folder):
    manifest=read(folder/'manifest.json')
    require(Path(engine.__file__).resolve().is_relative_to((FROZEN/'install').resolve()),'use frozen installation')
    for key in ('engine','motion','lattice','messages'):
        src=f'src/scout_navigation/scout_navigation/{key}.py'
        require(digest(Path(engine.__file__).with_name(key+'.py'))==manifest['source_sha256'][src],src)
    if folder==OLD:
        count=667
    else:
        count=N
        seal=read(folder/'sealed.json')
        require(folder.name.startswith('oct86.') and seal['frames']==count and
                all(digest(folder/key)==v for key,v in seal['sha256'].items()),'unverified new recording')
    index=[json.loads(line) for line in (folder/'frames.jsonl').read_text().splitlines()]
    primary=[r['result'] for line in (folder/'replay.jsonl').read_text().splitlines()
             if (r:=json.loads(line))['topic']=='navigation_status']
    require(len(index)==len(primary)==count==manifest['frames'],'incomplete recording')
    grid=Evidence(primary)
    lock=previous=None
    states,stop,transitions=Counter(),Counter(),Counter()
    checks=[]
    for n,(row,main) in enumerate(zip(index,primary,strict=True),1):
        msgs=read_frame(folder,row)
        status,lock=primary_status(row,msgs,main['ok'],lock)
        require(n==row['frame'] and status==main and status['execution']=='idle' and
                all(not status[k] for k in ('prior_gates','prior_cells','swept_prior_cells','swept_hard_cells',
                                           'swept_unsupported_cells')),'prior, execution, or audit issue')
        if folder!=OLD:
            require(fingerprint(msgs['ht'],msgs['odom'])==row['consumed'],'wrong consumer fields')
        pose=xytheta(msgs['odom'].pose.pose)
        require(dist(pose,main['measured_pose'][:3])<1.e-9,'measured pose')
        grid.update(n,decode_grid(msgs['ht']),status)
        body=geometry((0.,0.),(*pose,0),(0.,0.))[0]
        reasons={r for q in body if (r:=grid.missing(q,n))}
        stop['+'.join(sorted(reasons)) if reasons else 'full_support']+=1
        states[main['status']]+=1
        if previous is not None:
            sweep,gates,origin=previous
            now=grid.assess(n,sweep,gates)
            key=('retained' if status['ok'] else 'cleared')+('_old_evidence_pass' if now['admissible']
                                                            else '_old_evidence_fail')
            transitions[key]+=1
            checks[-1]['next']=dict(frame=n,status=status['status'],published=bool(status['ok']),
                moved_xy_m=dist(origin[:2],pose[:2]),yaw_change_rad=angle(pose[2]-origin[2]),
                withdrawn_edges=status['changes'].get('withdrawn',0),old_geometry=now)
            previous=None
        if main['ok']:
            sweep,gates,assessment=check_path(msgs['path'],status,grid,n)
            checks.append(dict(frame=n,ns=row['ns'],state=status['status'],points=len(msgs['path'].poses),
                               length_xy_m=status['path_m'],word=status['word'],assessment=assessment))
            previous=sweep,gates,pose
    return dict(archive=str(folder),frames=count,index_sha256=digest(folder/'frames.jsonl'),
                primary_sha256=digest(folder/'replay.jsonl'),checker_sha256=digest(Path(__file__)),
                states=states,locked_goal=lock,stop_support=stop,transitions=transitions,
                authorized_count=len(checks),authorized=checks,
                scope='Independent dense evidence history. Frozen sweep geometry and raw Path poses. '
                      'Next frame applies only to old geometry, not entry from new odometry or alternate paths. '
                      'No control, planner search, new model inference or safety ground truth.')


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('archive',type=Path)
    print(json.dumps(audit(cli.parse_args().archive.resolve()),allow_nan=False,indent=2))
