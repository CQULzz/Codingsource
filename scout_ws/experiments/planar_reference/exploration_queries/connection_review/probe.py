"""Postmortem finite primitive scan. Never feed any trial into the original page."""
from trace import *
import csv
import io


def catalog():
    src=source()
    folder=DEST/'trace_01'
    seal=read(folder/'sealed.json')
    assert seal['protocol']==REG_D and seal['script']==sha((HERE_D/'trace.py').read_bytes())
    for name,f in pages():
        path=folder/(name+'.json')
        p=json.loads(pin(path,seal['files'][path.name]))
        assert p['source_sha']==sha(f.read_bytes())
        yield name,f,p


def scan(m,s,t,b):
    old=b.get('quick')
    elbows=old['elbows'] if old else True
    first=old['tried'] if old else 0
    layer=Observe(m)
    layer.checking(None)
    if old:
        token=start(layer)
        a,log=original_quick(layer,s,t,elbows=elbows,limit=16)
        paid=end(layer,token)
        assert a is None and all(old[k]==v for k,v in json.loads(canonical(log)).items())
        assert paid['requests']==old['charge']['requests']
    all_words=connect.cluster(s,t,elbows=True)
    original=connect.cluster(s,t,elbows=elbows)
    ranked=sorted((connect.quote(s,w),w) for w in original)
    excluded={w for _,w in ranked[:first]}
    full=sorted((connect.quote(s,w),w) for w in all_words)
    extra=[(rank,price,w) for rank,(price,w) in enumerate(full,1) if w not in excluded]
    assert len(excluded)==first
    fresh=Observe(m)
    fresh.checking(None)
    trials=[]
    approved=None
    denied=Counter()
    for rank,price,w in extra[:64]:
        token=start(fresh)
        # One left-to-right replay until the first rejection, including S.
        z=fresh.replay(s,w)
        cost=end(fresh,token)
        result=dict(rank=rank,price_ns=price,word=w,original_mode=w in original,
                    accepted=z['ok'],charge=cost,parts=all_words[w])
        if z['ok']:
            stamp=start(fresh)
            pr=fresh.replay(s,w,audit=True)
            assert pr['ok'] and hit(pr['end'],t) and pr['ns']==price
            result.update(end=pr['end'],proof=pr,audit_charge=end(fresh,stamp))
            approved=result
        else:
            result.update(deny=z)
            denied[z['reason']]+=1
        trials.append(result)
        if approved:break
    return dict(start=s,target=t,original_elbows=old['elbows'] if old else None,
                original_tried=first,original_generated=len(original) if old else None,full_generated=len(full),
                not_originally_tried=len(extra),remaining=len(extra)-len(trials),trials=trials,
                first_approved=approved,rejections=dict(denied),
                probe_charge=total(z['charge'] for z in trials),known_failures_recheck=paid if old else None)


def report():
    records={}
    all_checks=[]
    for name,f,p in catalog():
        m,d,_=restore(f)
        assert d['cache_sha']==p['cache_before'] and d['evidence']==p['terrain']
        indices={}
        scans=[]
        for q in p['rows']:
            for rnd in q.get('rounds',[]):
                for j,b in enumerate(rnd['bound']):
                    if b['hit'] is not None or b.get('quick_ok'):continue
                    s,t=tuple(b['start']),tuple(b['target'])
                    k=(s,t,b.get('quick',{}).get('tried'),b.get('quick',{}).get('elbows'))
                    if k not in indices:
                        idx=len(scans)
                        indices[k]=idx
                        scans.append(dict(index=idx,links=[],**scan(m,s,t,b)))
                    scans[indices[k]]['links'].append([q['index'],rnd['round'],j+1])
        records[name]=scans
        print(name,[(s['index'],s['links'],len(s['trials']),(s['first_approved'] or {}).get('rank')) for s in scans],flush=True)
        assert not m.layer.cache
    safe()
    return dict(protocol=REG_D,script=sha(Path(__file__).read_bytes()),original=sha((DEST/'trace_01/sealed.json').read_bytes()),pages=records)


if __name__=='__main__':
    result=report()
    dump(DEST/'primitive_probe.json',result)
