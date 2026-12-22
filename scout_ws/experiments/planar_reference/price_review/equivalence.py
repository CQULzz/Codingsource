"""Use the archived cases and all 12 ordered v28 nominations as independent post-hoc proof obligations."""
from cost_audit import DST, REG, ROOT, OUT, T, PROFILES, compact, sha, read, persist, sensors, CASES, ExitStack
from inputs import states, MeteredLayer
from posterior import cold
from planar import scalar_map, astar
from planar_reference.post_smooth.sight import simplify
from planar_reference.post_smooth.locked import fixed_dp as original
from planar_reference.price_review.ranked import fixed_dp as ranked
from scout_navigation.engine import ingress
from scout_navigation.connect import quote
from scout_navigation.terrain import Mission
from scout_navigation.engine import quantize
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'post_smooth'))
from study import october
import json
import inspect
import re
import argparse

HERE = Path(__file__).resolve().parent


def snapshot(function,layer,start,target,path):
    # Audit-only tracing of each completed layer, including full prefix words.
    source,first = inspect.getsourcelines(function)
    needle,field = ('if not following:', 'following') if function is original else ('if not selected:', 'selected')
    line = first+next(i for i,z in enumerate(source) if z.strip()==needle)
    labels=[]
    def watch(frame,event,arg):
        if event=='line' and frame.f_lineno==line:
            labels.append(dict(frame.f_locals[field]))
        return watch
    def enter(frame,event,arg):
        return watch if frame.f_code is function.__code__ else None
    proof={}
    sys.settrace(enter)
    try:
        plan=function(layer,start,target,path,sha(compact(path)),proof)
    finally:
        sys.settrace(None)
    assert len(labels)==len(proof['layers'])
    replay=None
    if plan:
        replay=layer.replay(start,plan['word'],audit=True)
        assert replay['ok'] and replay['end']==plan['end'] and replay['ns']==plan['ns']
    return plan,proof,labels,replay,layer.report()


def compare(tag,m,root,target,xy):
    # The witness layer is independent per route. No candidate is issued.
    a,old,prior,r0,work0 = snapshot(original,MeteredLayer(m,16384),root,target,xy)
    b,new,after,r1,work1 = snapshot(ranked,MeteredLayer(m,16384),root,target,xy)
    assert prior==after and a==b and r0==r1 and old.get('exhausted')==new.get('exhausted')
    assert old['candidates']==new['candidates'] and work1['requests']<=work0['requests']
    certs = 0
    for c in new['certificates']:
        i=c['step']
        assert prior[i-1][c['to']]==c['winner']
        parents=prior[i-2] if i>1 else {root:(0,'')}
        for key,u,move in c['skipped']:
            g,w=parents[u]
            assert key==(g+quote(u,move),w+move) and key>=c['winner']
            v=u
            for cmd in move:
                v=T.next_state(v,cmd)
            assert v==c['to']
            certs+=1
    assert certs==new['skipped']
    assert all(d in old['denials'] for d in new['denials'])
    if not b:
        i=new['exhausted']
        assert all(d in new['denials'] for d in old['denials'] if d['step']==i)
    return dict(tag=tag,root=root,target=target,xy_sha=sha(compact(xy)),nodes=len(xy),plan=a,
                first_empty_layer=old.get('exhausted'),labels_compared=sum(map(len,prior)),
                layers_compared=len(prior),label_sha256=sha(compact([sorted(q.items()) for q in prior])),
                proof_sha256=sha(compact(new['certificates'])),documented_skips=certs,
                original_checked=old['candidates'],ranked_checked=new['checked_candidates'],
                exhaustive_units=work0['requests'],ranked_units=work1['requests'],forced_replay=r1,
                exhaustive_rejections=len(old['denials']),ranked_rejections=len(new['denials']))


def single_state():
    path=OUT/'post_smooth/first'
    assert sha((path/'results.jsonl').read_bytes())=='f711af78017bf6aa105a656ae072aca1e0e3e3cc8f179b8820ca6b6a1e5415a4'
    rows=list(map(json.loads,(path/'results.jsonl').read_bytes().splitlines()))
    results=[]
    for case in (*CASES,'oct86'):
        for m,measured,goal,info,prefix in (october() if case=='oct86' else states(case)):
            layer=MeteredLayer(m,16384)
            bridge,why=ingress(layer,measured)
            assert why is None
            root=bridge['root']
            target=(*quantize(goal),None)
            cost,origin,meta,_=scalar_map(m,'mean')
            raw,search=astar(cost,origin,root[:2],target[:2])
            for smooth in (False,True):
                tag=case+'_v'+str(m.version)+('_mean_ps16' if smooth else '_mean')
                old=next(r for r in rows if r['tag']==tag)
                assert compact(info)==compact(old['state']) and compact(search)==compact(old['search'])
                if raw is None:
                    assert old['status']==search['status']=='goal_excluded'
                    results.append(dict(tag=tag,unchanged=search['status']))
                    continue
                xy,check=simplify(cost,origin,raw,smooth)
                assert sha(compact(xy))==old['xy_sha256']
                result=compare(tag,m,root,target,xy)
                assert compact(result['plan'])==compact(old['plan'])
                assert result['first_empty_layer']==old['dp'].get('exhausted')
                assert result['exhaustive_units']==sum(old['stages'].get(k,{}).get('requests',0) for k in ('fixed_dp','atomic_replay'))
                results.append(result)
                print(tag,result['exhaustive_units'],result['ranked_units'],result['first_empty_layer'],flush=True)
    assert len(results)==16
    return results


def menu_state(price):
    with ExitStack() as stack:
        stream=sensors(stack)
        for i in range(1,29):
            v,packet,p,g,binding,physical=next(stream)
            assert i==v
            addr=(*quantize(p),g or 0)
            if i==1:
                m=Mission('tunnel193',addr,sim_prior=True,start_xy=(0.,0.),layer_factory=lambda m:None)
            m.ingest_ht(packet,task='tunnel193',parent=i-1,root=addr)
    assert m.version==28
    bridge,why=ingress(MeteredLayer(m,16384),(*p,g))
    assert why is None
    root=bridge['root']
    cost,origin,meta,_=scalar_map(m,'mean')
    results=[]
    for profile in PROFILES:
        pages=price['planar'][profile]
        archived=pages['rows'][27]['budgeted']
        for index,port in enumerate(pages['ports'],1):
            t=(*port,None)
            raw,search=astar(cost,origin,root[:2],t[:2])
            xy,check=simplify(cost,origin,raw,profile==PROFILES[1])
            if index<=len(archived):
                q=archived[index-1]
                assert sha(compact(raw))==q['raw_sha'] and sha(compact(xy))==q['xy_sha']
            record=compare(f'{profile}_p{index:02}',m,root,t,xy)
            record.update(raw_sha=sha(compact(raw)),rank=index,profile=profile,source_version=28,
                          actually_tried=index<=len(archived),shadow_only=True)
            results.append(record)
            print(record['tag'],record['exhaustive_units'],record['ranked_units'],record['first_empty_layer'],flush=True)
    assert len(results)==24
    return results


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--out',required=True)
    key=p.parse_args().out
    assert re.fullmatch('[A-Za-z0-9_-]+',key)
    price=read(DST/'price.json')
    assert price['registration']==REG and price['limited_candidates_without_gate_denials']>0
    cold()
    a=single_state()
    b=menu_state(price)
    data=dict(registration=REG,price=sha((DST/'price.json').read_bytes()),
              source={p.name:sha(p.read_bytes()) for p in HERE.glob('*.py')},
              paired_single_state=a,v28_candidates=b,total_labels=sum(x.get('labels_compared',0) for x in a+b),
              skipped_with_proof=sum(x.get('documented_skips',0) for x in a+b),all_equal=True)
    persist(DST/(key+'.json'),data)


if __name__=='__main__':
    main()
