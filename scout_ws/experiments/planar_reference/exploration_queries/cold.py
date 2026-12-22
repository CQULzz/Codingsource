"""Run the original exploration state machine on one ordered prefix, keeping comparison inputs separate."""
from common import *
import argparse


def clean(z):
    if isinstance(z,dict):
        return {k:clean(v) for k,v in z.items() if k not in ('planner_ms','map_ms','scoring_ms')}
    if isinstance(z,(tuple,list)):
        return [clean(v) for v in z]
    return z


class Observed(Count):
    def replay(self,u,word,*,audit=False):
        if not rec.get('refreshing'):
            return super().replay(u,word,audit=audit)
        t=start(self)
        r=super().replay(u,word,audit=audit)
        rec['old_arcs'].append(dict(charge=end(self,t),valid=r['ok']))
        return r


class Graph(Roadmap):
    def refresh(self):
        if self.m.version==self.version:
            return super().refresh()
        rec['refreshing']=True
        t=start(self.m.layer)
        try:
            return super().refresh()
        finally:
            rec['refresh']=end(self.m.layer,t)
            rec['refreshing']=False

    def plan(self,goal,**kw):
        assert {k:v for k,v in kw.items() if k!='start'}==LIMITS
        t=start(self.layer)
        result=super().plan(goal,**kw)
        cost=end(self.layer,t)
        item=dict(goal=goal,charge=cost,answer=pack(result))
        if not result['ok']:
            item['causes']=policy._diagnose(self.m,result)
        rec['first' if self is planner.graph else 'follow'].append(item)
        return result


old_menu=policy._menu
def watch_menu(m,graph,*args,**kwargs):
    t=start(m.layer)
    ports,gains=old_menu(m,graph,*args,**kwargs)
    timing=end(m.layer,t)
    if m.version in targets:
        before=clocks()
        rec['batches'].append(dict(bootstrap=kwargs.get('bootstrap',False),ports=ports,charge=timing,
               previous_edges={k:len(getattr(graph,k)) for k in ('solution','edges','neighbors','previous')},
               input_cache_sha=cache_hash(m.layer),entries=len(m.layer.cache)))
        rec['capture_overhead'].append(time_since(before))
    return ports,gains


def prefix(tag,folder):
    global rec,planner,targets
    safe()
    cfg=CASES[tag]
    targets=cfg['targets']
    out=folder/tag
    out.mkdir()
    root=ROOT/cfg['folder']
    previous='0'*64
    planner=E.Engine(mode='exploration',sim_prior=True,policy=cfg['policy'])
    e=planner
    terrain.Layer=Observed
    E.Roadmap=Graph
    policy._menu=watch_menu
    callback_count=accepted=v=0
    joined=False
    audit=sha256()
    last=preview=None
    page_list=[]
    with ExitStack() as stack:
        journal=stack.enter_context((root/'planning_order.jsonl').open('rb'))
        feedback=stack.enter_context((root/'feedback/published_feedback.jsonl').open('rb'))
        bodies=stack.enter_context((root/'feedback/trajectory.jsonl').open('rb'))
        consumer=stack.enter_context(ZipFile(root/'consumer_cdr.zip'))
        observer=stack.enter_context(ZipFile(root/'rejection_cdr.zip'))
        wire=stack.enter_context(ZipFile(root/'wire.zip'))
        events=strings(wire,'execution_status')
        outputs=strings(wire,'navigation_status')
        ledger=stack.enter_context((out/'frames.jsonl').open('xb'))
        for seq,b in enumerate(journal,1):
            row=json.loads(b)
            sig=row.pop('sha256')
            assert row['seq']==seq and row['prev']==previous and digest(row)==sig
            previous=sig
            if row['kind']=='execution':
                assert not joined and row['exception'] is None and digest(state(e))==digest(row['before'])
                q=json.loads(row['raw'])
                assert q==next(events)[0]==json.loads(next(feedback))
                a=e.feedback(q['state'],q['path_stamp_ns'],q.get('source_version',q.get('version')))
                assert a==row['accepted'] and digest(state(e))==digest(row['after'])
                callback_count+=1
                accepted+=int(a)
                continue
            if row['kind']=='join':
                v+=1
                ns=v*TICK
                assert v<=targets[-1] and not joined and row['ns']==ns and digest(row['before'])==digest(state(e))
                joined=True
                q=json.loads(next(bodies))
                assert q['stamp_ns']==ns and q['source_status']==last
                if v>1:
                    assert q['source_version']==v-1 and q['nav_ack_ns']==(v-1)*TICK
                    assert math.dist(preview,(q['signed_m'],q['turn_rad']))<1e-11,(tag,v,preview,q['signed_m'],q['turn_rad'])
                raw={}
                for key in ('ht','odom'):
                    name=f'{ns}/{key}.cdr'
                    raw[key]=consumer.read(name)
                    assert raw[key]==observer.read(name) and sha(raw[key])==row['hashes'][key]
                pose,gear=Reader(raw['odom']).odom(ns)
                packet=Reader(raw['ht']).grid(ns)
                assert math.dist(pose[:2],q['odom_xyyaw'][:2])<1.e-7 and abs(math.remainder(pose[2]-q['yaw'],math.tau))<1.e-7
                prev=study_record.snapshot(e)
                rec=dict(v=v,first=[],follow=[],batches=[],old_arcs=[],capture_overhead=[],join=row['hashes'])
                t=clocks()
                e.ingest(packet,pose,gear)
                rec['ingest']=end(e.mission.layer,((0,0,0),t))
                t=start(e.mission.layer)
                result=e.plan()
                rec['plan']=end(e.mission.layer,t)
                result.update(map_ns=ns,plan_ns=ns)
                e.issued_ns,e.issued_version=ns,v
                rec['status']=result['status']
                rec['root']=e.mission.root
                rec['measured']=e.measured
                rec['callbacks']=callback_count
                rec['accepted']=accepted
                rec['original_plan_ms']=None
                report=study_record.record(e,result,prev)
                preview=motion(q['odom_xyyaw'],e.path)
                assert result['ok'] or not any(preview)
                rec['control_preview']=preview
                continue
            assert row['kind']=='issued' and joined and row['version']==v and row['ns']==ns
            joined=False
            last,wire_hash=next(outputs)
            stable={k:z for k,z in last.items() if k not in ('planner_ms','map_ms')}
            assert digest(stable)==row['stable_sha256'] and digest(last.get('exploration_choice'))==row['choice_sha256']
            a,b=clean(result),clean(last)
            assert a==b,(tag,v,'NAV',[(k,str(a.get(k))[:190],str(b.get(k))[:190]) for k in set(a)|set(b) if a.get(k)!=b.get(k)])
            assert digest(report)==digest(row['study']),(tag,v,'study')
            assert digest(state(e))==digest(row['after']),(tag,v,'after')
            d=e.decision or {}
            assert digest({k:d[k] for k in ('status','causes','failures','ports','cooling_sites') if k in d})==digest(row['failure_and_ports'])
            rec.update(replay_sha=digest(a),chain=sig,wire_sha=wire_hash,original_plan_ms=last['planner_ms'],
                       original_map_ms=last['map_ms'],fresh=row['fresh'])
            audit.update(rec['replay_sha'].encode())
            if v in targets:
                batches=rec['batches']
                assert batches and row['fresh'] and digest(batches[-1]['ports'])==digest(row['failure_and_ports']['ports'])
                assert len(rec['follow'])==row['study']['raw_trials']
                ordered=[p for batch in batches for p in batch['ports']]
                assert [p for p in ordered if lower(e.mission.root,p)+TICK<=15_000_000_000]==[r['goal'] for r in rec['first']]
                rec.update(study=report,original_choice=last['exploration_choice'],original_issued_word=last['word'],
                           final_menu=row['failure_and_ports'],bridge=e.bridge,full_nomination_count=len(ordered))
                info=capture_map(out,e,batches,report['evidence_sha256'])
                rec['map']=info
                file=out/f'v{v}.json'
                dump(file,rec)
                page_list.append(dict(v=v,record=file.name,sha256=sha(file.read_bytes()),map=info))
                print('matched page',tag,v,[len(z['ports']) for z in batches],len(rec['first']),len(rec['follow']),flush=True)
            rec.pop('refreshing',None)
            ledger.write(canonical({k:z for k,z in rec.items() if k not in ('first','follow','study','original_choice','final_menu','map') }|
                      dict(first_charge=total(r['charge'] for r in rec['first']),follow_charge=total(r['charge'] for r in rec['follow'])))+b'\n')
            if v%50==0:print('matched',tag,v,flush=True)
            if v==targets[-1]:
                assert sig==cfg['chain'] and seq==cfg['seq']
                break
    assert [r['v'] for r in page_list]==targets
    safe()
    result=dict(tag=tag,chain=previous,nav_sha256=audit.hexdigest(),callbacks=callback_count,accepted=accepted,
                approved_controls_checked=v-1,versions=v,ledger=sha((out/'frames.jsonl').read_bytes()),
                terminal_control_confirmed=False,pages=page_list)
    dump(out/'verified.json',result)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('label')
    arg=parser.parse_args().label
    assert re.fullmatch('cold_[0-9]+',arg)
    folder=OUT/arg
    folder.mkdir()
    dump(folder/'sources.json',{f.name:sha(f.read_bytes()) for f in (HERE/'inputs_only.py',HERE/'common.py',Path(__file__))})
    result={tag:prefix(tag,folder) for tag in CASES}
    dump(folder/'verified.json',result)
