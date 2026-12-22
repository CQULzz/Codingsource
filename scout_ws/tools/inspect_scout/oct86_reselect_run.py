"""Independently check October archived inputs and already computed alternative paths.

No search, middleware, synthetic route or simulated motion. Read each HT once in time
order. The previous plan is checked separately from the new one on this same map.
"""
from collections import Counter
from hashlib import sha256
from math import dist,fsum
import numpy as np
from draw import WS,OUT,require
from oct86_run import ROOT,REF,GOAL,FLAGS,geometry,read,write,read_wire,grid,expand,aligned,digest,HASHES

NAME='oct86_reselect'
WINDOW=(-23,48,-99,-28)
PIN='e580c64826b2d0c01ce32126c107b25c1ddd5221b7987c60deaee842d7d87f58'
N=358

class Fields:
    def __init__(self,m):
        self.m=m;self.o=500
        self.direct=np.zeros((1001,1001),bool)
        self.veto=np.zeros_like(self.direct);self.hard=np.zeros_like(self.direct)
        self.scores=np.full((8,1001,1001),np.nan,np.float32)
    def set_grid(self,ht,center):
        x,y=center;o=self.o
        require(max(abs(x),abs(y))<=o-120,'world extents')
        sl=np.s_[o+x-120:o+x+121,o+y-120:o+y+121]
        self.hard[sl]|=ht['hard']
        self.veto[sl]&=~ht['fresh']
        self.veto[sl]|=ht['ob']|self.hard[sl]
        self.direct[sl]=ht['me']&~self.veto[sl]
        for k in range(8):self.scores[k][sl]=ht['s'+str(k)]
    def pos(self,q):
        x,y=q;o=self.o
        require(max(abs(x),abs(y))<=o,'world crop overflow')
        return x+o,y+o
    def stop(self,goal):
        if goal is None:return None
        z=self.m.measured_sweep(None,goal)
        missing=[q for q in sorted(z) if not self.direct[self.pos(q)]]
        return dict(cells=len(z),supported=len(z)-len(missing),missing=len(missing),
            missing_cells=[list(q) for q in missing],hard=sum(int(self.hard[self.pos(q)]) for q in missing),
            veto=sum(int(self.veto[self.pos(q)]) for q in missing),full=not missing)
    def evaluate(self,geom):
        if geom is None:return None,None
        body,gates,_=geom
        required=body|{key[:2] for key in gates}|{self.m.centre(key) for key in gates}
        lost=[q for q in sorted(required) if not self.direct[self.pos(q)]]
        failures=[];reads=[]
        for key in sorted(gates):
            x,y,k,z=key;val=float(self.scores[k][self.pos((x,y))])
            require(np.isfinite(val),'absent score must be handled separately')
            passed=val>=z/100
            if not passed:failures.append([list(key),['direction',[x,y,k,val,z],-1.]])
            reads.append(dict(xy=[x,y],centre=list(self.m.centre(key)),channel=k,threshold=z/100,
                          score=val,passes=passed))
        return dict(sweep=len(body),required=len(required),readers=len(gates),missing=[list(q) for q in lost],
            hard_missing=[list(q) for q in lost if self.hard[self.pos(q)]],
            veto_missing=[list(q) for q in lost if self.veto[self.pos(q)]],
            failed_gates=failures,valid=not (lost or failures)),reads
    def crop(self,ht,centre):
        a,b,c,d=WINDOW
        i,j=self.pos((a,c));r,t=self.pos((b,d))
        u,v=a-centre[0]+120,c-centre[1]+120
        require(min(u,v)>=0 and max(u+b-a,v+d-c)<241,'raw map crop')
        sl=np.s_[i:r+1,j:t+1]
        raster=np.select([self.hard[sl],ht['ob'][u:u+b-a+1,v:v+d-c+1],self.veto[sl],self.direct[sl]],
                         [4,2,3,1],default=0).T[::-1]
        return [''.join(map(str,x)) for x in raster]


def run():
    report=read(REF/'engine_summary_v2.json')
    for name,h in report['checksums'].items():
        require(digest(REF/name)==h,'altered evidence '+name)
    base=REF/'frozen_v2';cur=REF/'engine_v2'
    rows=read(base/'frames.jsonl');other=read(cur/'frames.jsonl')
    v23=read(base/'v23.json');vis=read(base/'visual_22_26.json')
    require(digest(base/'visual_22_26.json')==PIN and rows==other and len(rows)==N and
        digest(base/'frames.jsonl')==digest(cur/'frames.jsonl') and not report['full_record_differences']
        and v23==read(cur/'v23.json') and vis['source_v23_sha256']==digest(base/'v23.json') and
        report['same_v23'] and report['frozen']==report['current'],'both completed independent records')
    ref=report['frozen'];sealed=read(ROOT/'sealed.json');man=read(ROOT/'manifest.json')
    require(sealed['lock_version']==20 and sealed['locked_goal']==GOAL and not man['control'] and
        not man['profile']['sim_prior'] and all(digest(ROOT/k)==h for k,h in sealed['sha256'].items()),'replay seal')
    original=read(OUT/'oct86_replay.json')
    require(original['seal_sha256']==digest(ROOT/'sealed.json') and original['source']==str(ROOT)
        and len(original['frames'])==N and original['raw_cdr']==2148,'original decoded identities')
    index=read(ROOT/'frames.jsonl')
    ht_summary={q.get('result',q)['stamp_ns']:q.get('result',q) for q in read(ROOT/'replay.jsonl') if q['topic']=='ht'}
    m=geometry(man);a=Fields(m)
    prev_geom=None;prior=None;was_full=False
    checks=[];windows=[];trigger_counts=Counter();adj=Counter();stat=Counter();orig=Counter()
    for v,(item,r,f) in enumerate(zip(index,rows,original['frames'],strict=True),1):
        ns=item['ns'];folder=ROOT/'frames'/f'{v:04d}'
        def blob(k):
            b=(folder/(k+'.cdr')).read_bytes()
            require(sha256(b).hexdigest()==item['sha256'][k],'original packet '+k)
            return b
        ht,centre=grid(blob('ht'),ns,ht_summary[ns])
        a.set_grid(ht,centre)
        od=read_wire(blob('odom'),'odom',ns)[0];pose=[*od['xyz'][:2],od['yaw']]
        path=[[x,y,h] for x,y,_,h in read_wire(blob('path'),'path',ns)[0]]
        act=read_wire(blob('actions'),'actions',ns)[0]
        status=read_wire(blob('navigation_status'),'navigation_status',ns)[0]
        glob=read_wire(blob('global_path'),'path',ns)[0]
        rec=r['recorded'];q=r['selected'];ok=q['ok'];stat[q['status']]+=1;orig[rec['status']]+=1
        require(v==r['frame']==item['frame']==f['v']==status['version'] and
                ns==r['ns']==f['ns']==status['map_ns']==status['plan_ns']==status['stamp_ns'] and
                aligned(pose,r['pose']) and pose==f['pose'] and r['prior_target']==prior and
                path==f['path'] and len(path)==rec['poses']==status['path_poses'] and
                act=={key:status[key] for key in ('version','stamp_ns','plan_ns','ok','word')} and
                act['word']==status['word']==rec['word']==f['word'] and
                status['status']==item['state']==rec['status']==f['state'] and
                status['target']==rec['target'] and status['ok']==bool(path)==bool(glob)==bool(act['word'])
                and status['execution']=='idle' and not status['prior_cells'] and not status['prior_checks'],
                f'v{v} original scan, pose, path and receipt')
        if v>=20:require(rec['target']==GOAL and r['explicit_fixed']['status']==rec['status'],'fixed after lock')
        stop=a.stop(prior);trigger=bool(prior and was_full and not stop['full'])
        require(r['prior_target_current_stop']==stop and r['trigger']==trigger and
                (not trigger or not r['old_plan']['ok']) and (trigger or not prior or prior==q['target'])
                and (trigger or q==r['old_plan']),'stop-trigger policy')
        if trigger:trigger_counts[q['status']]+=1
        old,old_reads=a.evaluate(prev_geom)
        require(old==r['old_geometry_now'],f'v{v} old body or reader check')
        if old:
            adj['tested']+=1
            if not old['valid']:
                adj['invalid']+=1
                adj['invalid_then_verified' if ok else 'invalid_then_empty']+=1
                adj['both' if old['missing'] and old['failed_gates'] else 'support' if old['missing'] else 'gate']+=1
            else:adj['valid']+=1
        require(ok==bool(q['word'])==bool(q['path'])==bool(q['global_poses'])==(q['status']=='verified')
            and q['poses']==len(q['path']) and (not ok or (r['ingress'] and len(q['word'])+1==q['poses']
            and q['word']==q['ingress']+q['grid_word'] and aligned(pose,q['path'][0])
            and aligned(q['target'],q['path'][-1]))),'alternative path boundary')
        if ok:
            geom=expand(m,dict(q,swept_support_cells=q['measured_cells'],directional_gates=q['scored_readers']),q['path'])
            route,reads=a.evaluate(geom)
            require(route['valid'] and abs(fsum(dist(x[:2],y[:2]) for x,y in zip(q['path'],q['path'][1:]))
                -q['stats']['translation_m'])<1.e-8,'approved geometry')
        else:geom=route=reads=None
        after=a.stop(q['target'])
        if ok:require(after['full'],'approved station')
        if 22<=v<=26:
            s=vis['frames'][v-22]
            require(s['frame']==v and s['ns']==ns and s['measured_pose']==r['pose'] and
                    s['auto_final']['poses']==q['path'] and s['auto_final']['readers']==(reads or [])
                    and s['previous_route_recheck']==old and
                    (not old or s['previous_route_for_diagnostic_only']['readers']==old_reads),'published window')
            if v in (22,23):
                require((v!=22 or all(aligned(x,y) for x,y in zip(path,q['path'],strict=True)))
                    and (v!=23 or (v23['replacement']==q and
                        sorted(geom[0])==list(map(tuple,v23['body_cells'])))),'route reference')
            focus=[]
            for xy,ss in zip(((27,-73),(3,-91),(9,-52),(11,-68)),s['current_masks'],strict=True):
                i,j=xy[0]-centre[0]+120,xy[1]-centre[1]+120
                mask=dict(cell=list(xy),**{k:bool(ht[k][i,j]) for k in FLAGS})
                require(mask==ss,'focus match')
                focus.append(dict(**mask,scored=int(np.isfinite(a.scores[(slice(None),)+a.pos(xy)]).sum()),
                    hard_history=bool(a.hard[a.pos(xy)]),effective_veto=bool(a.veto[a.pos(xy)])))
            windows.append(dict(v=v,ns=ns,t_s=f['t_s'],pose=pose,raw_path=path,raw_status=rec['status'],
                auto_path=q['path'],auto_word=q['word'],target=q['target'],auto_status=q['status'],why=q['why'],
                previous_stop=stop,final_stop=after,stop_original=a.stop(GOAL),prior_target=prior,trigger=trigger,
                old_geometry=old,new_geometry=route,previous_reads=old_reads,reads=reads,focus=focus,
                prior_stop_cells=sorted(m.measured_sweep(None,prior)),final_stop_cells=sorted(m.measured_sweep(None,q['target'])),
                old_body=sorted(prev_geom[0]) if prev_geom else [],new_body=sorted(geom[0]) if geom else [],
                first_control=s['auto_final'].get('first_control'),first_translation=s['auto_final'].get('first_translation'),
                stats=q['stats'],withdrawn=s['withdrawn_graph_edges'],world_cells=WINDOW,rows=a.crop(ht,centre)))
        checks.append(dict(v=v,ns=ns,t_s=f['t_s'],pose=pose,ingress=r['ingress'],recorded=rec['status'],
            selected=q['status'],trigger=trigger,old_goal=prior,selected_goal=q['target'],previous_stop=stop,
            old_geometry=old,verified_geometry=route))
        prior=q['target'];was_full=bool(after and after['full']);prev_geom=geom
    require(stat==ref['states']['selected'] and orig==ref['states']['recorded']==sealed['states'] and
        sum(t['ingress'] for t in checks)==ref['ingress']==205 and trigger_counts==ref['trigger_results'] and
        all(ref['adjacent'][k]==adj[k] for k in ('tested','invalid','valid','invalid_then_verified','invalid_then_empty'))
        and [adj['support'],adj['gate'],adj['both']]==[20,30,19] and
        sum(t['selected']=='verified' and t['selected_goal']!=GOAL for t in checks)==117,'aggregate checks')
    require([q['v'] for q in checks if q['selected']=='verified' and q['selected_goal']==GOAL]==[20,21,22]
            and [q['v'] for q in checks if q['recorded']=='verified']==[20,21,22] and
            next(q['v'] for q in checks[23:] if q['verified_geometry'])==41,'timeline caption')
    result=dict(scope='Archived October poses only. Rescan of previously computed paths, no control or search.',
        original_source=str(ROOT),alternative_sources=[str(base),str(cur)],sha256=HASHES,
        locked_goal=GOAL,ingress=sum(t['ingress'] for t in checks),raw_status=orig,auto_status=stat,
        trigger_result=trigger_counts,adjacent=adj,window=windows,frames=checks,
        codes=['unknown','supported','current quality veto','previous veto','hard at or before frame'])
    write(OUT/(NAME+'.json'),result)
    print(dict(orig),dict(stat),dict(trigger_counts),dict(adj),flush=True)

if __name__=='__main__':run()
