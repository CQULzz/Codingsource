"""Independent ordinal + eight-key join of the two presealed products, no planner or raw runs."""
from collections import Counter,defaultdict
from contextlib import ExitStack
from pathlib import Path
from hashlib import sha256
from math import fsum
import json,gzip,csv
from draw import WS,OUT,require
from door_run import digest

D=WS/'evidence/perception/directional_geometry_v1'
G=WS/'evidence/garage/blind_direction_geometry_01'
J=D/'join'
NAME='blind_direction'
STAGES=('start','full','end')
OFF=((12,0),(9,9),(0,12),(-9,9),(-12,0),(-9,-9),(0,-12),(9,-9))
DXY=((1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1),(0,-1),(1,-1))
V=('scene','version','cx','cy','k')
INT=(*V,'dx','dy','base_z_m')
LABEL=('clear','uncertain','touch_or_near','hit')
PIN_SCORE='bd24f7c2c78f7934106381e42b6f342aca795e1fadf42399fcf555015e491467'
PIN_GEO='5877f81154241a03c346533b972173fb8253bb1afe94fd3d8a990fe0925e5a12'
PIN_QUERY='ca18481795a9018143ba6d21b8186fed62049aa91fb00f67e99c19587d00c039'
PIN_READY='e848bed9f865729b91aff61d984eff33cd759c28d89d2a01652a8e7b6455fbdf'
def js(p):return json.loads(p.read_bytes())
def key(d):return tuple(d[k] for k in V)
def pin():
    ready=js(G/'READY_FOR_PERCEPTION.json');frozen=js(D/'observations/frozen.json');link=js(J/'linkage.json')
    require(ready['ready_for_join'] and not ready['scoring_data_read'] and ready['original_order'] and
        link['ready']==digest(G/'READY_FOR_PERCEPTION.json')==PIN_READY and
        link['query']==ready['source_query_sha256']==frozen['query']==digest(D/'blind/queries.jsonl')==PIN_QUERY and
        ready['keys']==list(INT) and ready['sealed_manifest_sha256']==link['geometry']==PIN_GEO and
        ready['table_sha256']==digest(G/'actions.csv')==link['table'] and ready['details_sha256']==digest(G/'details.jsonl.gz')
        and frozen['method']==digest(D/'PAIRING.md') and link['scores']==PIN_SCORE,'paired manifests')
    pins={}
    for manifest,sig in [(D/'SCORES.sha256',PIN_SCORE),(G/'SEALED.sha256',PIN_GEO)]:
        require(digest(manifest)==sig,'sealed manifest')
        for line in manifest.read_text().splitlines():
            h,k=line.split('  ',1);path=manifest.parent/k
            require(path.resolve().is_relative_to(manifest.parent.resolve()) and digest(path)==h,'changed item '+str(k))
            pins[str(path.relative_to(WS))]=h
    for p in [G/'READY_FOR_PERCEPTION.json',G/'SEALED.sha256',D/'SCORES.sha256',J/'linkage.json',J/'cohorts.json',
        J/'joined.jsonl.gz',J/'matrix.csv',J/'opportunity.csv',J/'pairs.csv',J/'stations.csv',J/'reference_rows.jsonl.gz']:
        pins[str(p.relative_to(WS))]=digest(p)
    return pins
def state(code,full):
    if code==3:return 'blocked_at_start'
    if code:return 'uncertain_start'
    return 'new_block' if full==3 else 'clear' if full==0 else 'uncertain_sweep'
def tri(vals):
    return None if None in vals else fsum(vals)/len(vals)
def read_min(vals):return None if None in vals else min(vals)
def verify_reader(q,r,ev):
    x,y,k=q['cx'],q['cy'],q['k'];dx,dy=DXY[k];o=OFF[k]
    required={(x+i,y+j) for i in {0,dx} for j in {0,dy}}
    readers=ev['readers'];support=ev['areas']['support']
    require((dx,dy)==(q['dx'],q['dy']) and len(readers)==len(required) and
        {tuple(u['c']) for u in readers}==required and readers[0]['c']==[x,y],'closed-cell supercover')
    require(sum(support[t] for t in ('direct','only_prior','veto','unknown'))==support['n'] and
            (not (support['veto'] or support['unknown']))==r['support'] and
            (support['direct']==support['n'])==r['direct'],'support gate')
    dr=[];pix=[];ctr=[];missing=0;low=False;historic=False;unpaid=0
    for u in readers:
        h=u['all_heads'];z=u['center8'];m=z['scores'];i,j=u['c'];score=u['score']
        require(u['q']==[i+o[0],j+o[1]] and len(h)==len(m)==8 and u['k']==k and
            h[k]==score==m[k] and tri(h)==u['pixel'] and tri(m)==z['mean'] and
            z['present']==sum(v is not None for v in m) and (score is not None)==(u['cause']=='scored'),'gate')
        if score is None:
            missing+=1;unpaid+=int(not u['prior_pair'])
        else:low|=score<.50
        historic|=u['low'] is not None and u['low']<.50
        dr.append(score);pix.append(tri(h));ctr.append(tri(m))
    v={'dir':read_min(dr),'pixel':read_min(pix),'center':read_min(ctr)}
    test={k:None if s is None else s>=.50 for k,s in v.items()}
    current=r['support'] and not low and not unpaid
    require(r['minimum']==v and r['read']==test and r['original_no_low']==current and
            r['original']==(current and not historic) and (r['original_reason']=='ok')==r['original'] and
            r['flags']['absent']==missing and r['flags']['current_low']==low and r['flags']['history_low']==historic
            and r['flags']['missing_unpaid']==bool(unpaid) and r['flags']['prior_read_count']==missing-unpaid and
            r['flags']['context8_direct']==all(u['center8']['all_direct'] for u in readers),'raw/mean decisions and prior/history')
    return support
def collect():
    pins=pin();geo={};ids={}
    with gzip.open(G/'details.jsonl.gz','rt') as fp:
        for g,row in enumerate(map(json.loads,fp),1):
            require(row['geometry_id']==g and len(row['states'])==3,'geometry_id')
            stages=[max([u['s'][0],*u['s'][3:7]]) for u in row['states']]
            for i in row['ids']:
                require(i not in ids,'duplicate ordinal');ids[i]=g
            geo[g]=(row['key'],stages,row['ids'],row if set(row['ids'])&{9261,4245,6372} else None)
    require(len(geo)==18976 and sorted(ids)==list(range(1,29225)),'unique keys and reverse indices')
    unique={};seen=set();stats=defaultdict(Counter);cases={};co=defaultdict(Counter);sites=defaultdict(list)
    overview=Counter();reasons=Counter();cross=defaultdict(Counter);examples=[];current_low=[];per_sub=defaultdict(Counter)
    with ExitStack() as stack:
        def itr(p):
            file=stack.enter_context(gzip.open(p,'rt') if p.suffix=='.gz' else p.open('r',newline=''))
            return csv.DictReader(file) if p.suffix=='.csv' else map(json.loads,file)
        inputs=(itr(D/'blind/queries.jsonl'),itr(D/'observations/verdicts.jsonl'),itr(D/'observations/details.jsonl.gz'),
                itr(G/'actions.csv'),itr(J/'joined.jsonl.gz'))
        for i,(q,r,e,a,j) in enumerate(zip(*inputs,strict=True),1):
            require(i==int(a['id'])==r['id']==e['id']==j['id'] and set(q)==set(INT) and
                all(type(q[k])(a[k])==q[k] for k in INT) and key(q)==key(r)==key(j) and
                all(j[k]==v for k,v in r.items()) and key(q) not in seen,'ordinal/key join '+str(i))
            seen.add(key(q));site=key(q)[:-1];s=q['scene'];k=q['k'];g=int(a['geometry_id']);key0=[s,q['cx'],q['cy'],k]
            name,code,refs,body=geo[g];first=tuple(key0) not in unique
            require(ids[i]==g==j['geometry_id'] and name==key0 and first==j['first'] and
                    unique.setdefault(tuple(key0),g)==g and (i-1)%8==k,'geometry reuse')
            trans=state(code[0],code[1])
            require(all(a[z+'_solids']==LABEL[n] for z,n in zip(STAGES,code,strict=True)) and
                    a['transition_solids']==trans==j['g']['solids'],'base or wheel union')
            su=verify_reader(q,r,e)
            supported=r['support'];dr=r['direct'];raw=r['read']['dir'];flag=r['flags'];now=r['original_no_low'];final=r['original']
            strict=dr and flag['context8_direct'] and None not in r['read'].values()
            sites[site].append((k,strict));typ='missing' if raw is None else 'pass' if raw else 'low'
            for group in ['all',s,'all_earliest' if first else 'all_repeat',s+'_v'+str(q['version'])]:
                stats[group]['rows']+=1;stats[group][trans]+=1;stats[group][trans+'_supported']+=supported
                stats[group]['current_pass']+=now;stats[group]['original_pass']+=final
                stats[group]['direct']+=dr;stats[group]['support']+=supported
                stats[group]['direct_scored']+=dr and raw is not None;stats[group]['strict']+=strict
            co[trans][typ]+=1;co[trans]['any_hard']+=su['hard_current']>0
            co[trans]['veto_unknown']+=bool(su['veto'] and su['unknown'])
            co[trans]['veto_only']+=bool(su['veto'] and not su['unknown'])
            co[trans]['unknown_only']+=bool(su['unknown'] and not su['veto'])
            if trans=='new_block' and raw is not None:examples.append(i)
            if supported and not now:reasons['low_and_missing' if flag['current_low'] and flag['missing_unpaid'] else
                            'low' if flag['current_low'] else 'missing_unpaid']+=1
            if supported and not now and flag['current_low']:current_low.append(i)
            if now and not final:reasons['history']+=1;reasons['history_direct']+=dr
            overview['all_gates']+=len(e['readers']);overview['in_prior']+=supported and not dr
            overview['direct_current_missing']+=dr and raw is None
            overview['final_prior']+=final and (not dr or flag['prior_read_count']>0)
            for label,test in [('all',True),('supported',supported),('direct',dr),('direct_scored',dr and raw is not None),('common',strict)]:
                if not test:continue
                z=per_sub[label];z['n']+=1;z['current_'+typ]+=1;z['new']+=trans=='new_block';z['initial']+=trans=='blocked_at_start'
                z['final']+=final;z['no_history']+=now;z['clear']+=trans=='clear'
                for t in ('pixel','center'):
                    q2=r['read'][t];key2='missing_at_least_one' if None in (raw,q2) else 'both_pass' if raw and q2 else 'first_only' if raw else 'second_only' if q2 else 'both_reject'
                    cross[label+'_'+t][key2]+=1
            if i in (9261,4245,6372):cases[i]=dict(query=q,score=r,original_reads=e,geometry=body)
    require(len(seen)==29224 and len(unique)==18976 and len(sites)==3653 and
            all([k for k,_ in ss]==list(range(8)) for ss in sites.values()),'cohort')
    overview['full_stations']=sum(all(b for k,b in q) for q in sites.values())
    ref=js(J/'cohorts.json')
    for g in ('new_block','blocked_at_start'):
        a=ref['support_outcomes']['solids_'+g]
        require(a['all']==stats['all'][g] and a['supported']==stats['all'][g+'_supported'] and
            all(a['raw_'+t]==co[g][t] for t in ('pass','low','missing')),'formal cohort')
    with (J/'opportunity.csv').open() as fp:
        matched=0
        for r in csv.DictReader(fp):
            m=r['group']
            if m not in stats or r['shape']!='solids':continue
            t=r['transition'];matched+=1
            require(int(r['events'])==stats[m][t] and int(r['support_pass'])==stats[m][t+'_supported'] and
                int(r['unsupported'])==int(r['events']) and not any(int(r[k]) for k in ('lost_to_current_or_unpaid','lost_to_history','original_pass')),'formal opportunity')
        require(matched==len(stats)*2,'all strata')
    with (J/'pairs.csv').open() as fp:
        matched=0
        for r in csv.DictReader(fp):
            if r['group']=='all' and r['stratum'] in ('direct_scored','common') and r['shape']=='solids' and r['first']=='dir' and r['second'] in ('pixel','center'):
                k=r['stratum']+'_'+r['second'];matched+=1
                require(r['transition']=='clear' and all(int(r[t])==cross[k][t] for t in ('both_pass','first_only','second_only','both_reject','missing_at_least_one')),'formal agreement')
        require(matched==4,'paired rows')
    with (J/'matrix.csv').open() as fp:
        matched=0
        for r in csv.DictReader(fp):
            if r['group']!='all' or r['stratum'] not in per_sub or r['shape']!='solids':continue
            z=per_sub[r['stratum']]
            if r['reader'] not in ('dir','original','original_no_low'):continue
            matched+=1
            require(int(r['n'])==z['n'] and all(sum(int(r[label+'_'+suffix]) for suffix in ('pass','reject','missing'))==z[key]
                for label,key in [('start','initial'),('new','new'),('clear','clear')]),'formal geometry')
            passed=sum(int(r[t+'_pass']) for t in ('start','new','clear'))
            require(passed==z[{'dir':'current_pass','original':'final','original_no_low':'no_history'}[r['reader']]],'formal policy')
        require(matched==15,'matrix rows')
    require(examples==[9261] and len(current_low)==3 and cases[9261]['geometry']['states'][0]['s'][3]==0 and
        cases[9261]['geometry']['states'][1]['s'][3]==3 and cases[4245]['score']['original_reason']=='latched_low',
        'witnesses')
    out=dict(inputs=pins,scope='Fixed v1 sampled poses and forward candidates, 10 pages. Static base + four noncontact wheel cylinders only. No controller, no outcome estimate.',stats=stats,
        geometry_current=co,counts=overview,current_and_history=reasons,pairs=cross,subsets=per_sub,
        primary_new_after_support=stats['all']['new_block_supported'],incremental_rejection_rate=None,
        supported_current_low_ids=current_low,scored_new_ids=examples,cases=cases)
    (OUT/(NAME+'.json')).write_text(json.dumps(out,ensure_ascii=False,allow_nan=False,indent=1)+'\n')
    print(dict(stats['all']),dict(stats['all_earliest']),overview,reasons,co['new_block'],current_low,flush=True)
    return out
if __name__=='__main__':collect()
