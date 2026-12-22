"""Verify the menu witness at v196. No new candidate creation, search or execution.

Use only the sealed menu (including its archived short-exit trial words) on the
v196 map. Read later measured cells and original motion as a second, separate pass.
"""
from collections import Counter
from functools import lru_cache
from hashlib import sha256
from math import cos,sin,tau,hypot,dist,ceil,pi,remainder
from pathlib import Path
from zipfile import ZipFile
import sys,gzip,json
import numpy as np
from draw import WS,OUT,require
from door_run import digest
from tunnel193_run import write
from tunnel120_run import grid,read_cdr
from sensor_run import command
from indoor391_v31b_run import ROOT,ARMS,TICK

NAME='indoor391_v196'
REF=WS/'evidence/exploration/heading_exit391'
FREEZE=REF.parent/'tunnel120_v3_1'
DATA=ROOT/ARMS['pair_path_ticks']
SOURCES={}
WITNESS=(284,-48)
CELL=.04
REG='9e79a8cf57384d453229e03c503d916ad0ac488be32207d111dba6ce47684ce9'


def pin(p):
    key=str(p.relative_to(WS) if p.is_relative_to(WS) else p)
    if key not in SOURCES:SOURCES[key]=digest(p)
    return SOURCES[key]


def read(p):
    pin(p)
    with (gzip.open if p.suffix=='.gz' else open)(p,'rb') as f:
        return [json.loads(s) for s in f] if p.suffix=='.jsonl' else json.load(f)


def geometry():
    require(pin(REF/'REGISTERED.md')==REG and pin(FREEZE/'checked.json')=='197fcd3e514458a33b0a542cb0e9f6010b2f06459997f38b11fb6dc4cdc05150' and
         pin(FREEZE/'sources.sha256')==read(FREEZE/'checked.json')['sources_manifest_sha256'],'registered evidence')
    hashes={f:h for h,f in (r.split(None,1) for r in (FREEZE/'sources.sha256').read_text().splitlines())}
    for name in ('motion','lattice','explore'):
        k='src/scout_navigation/scout_navigation/'+name+'.py'
        require(pin(WS/k)==hashes[k],'geometry mismatch')
    sys.path.insert(0,str(WS/'src/scout_navigation'))
    from scout_navigation import motion
    sys.path.pop(0)
    return motion


class Mission:
    def __init__(self):
        self.o=500;shape=(1001,1001)
        self.seen,self.me,self.direct,self.veto,self.hard=[np.zeros(shape,bool) for _ in range(5)]
        self.scores=np.full((8,)+shape,np.nan,np.float32)
    def ingest(self,a,c):
        x,y=c;o=self.o
        require(max(abs(x),abs(y))<=o-120,'map extent')
        sl=np.s_[o+x-120:o+x+121,o+y-120:o+y+121]
        self.hard[sl]|=a['hard'];self.veto[sl]&=~a['fresh'];self.veto[sl]|=a['ob']|self.hard[sl]
        self.me[sl]|=a['me'];self.seen[sl]|=a['me']|a['hard']
        self.direct[sl]=a['me']&~self.veto[sl]
        for k in range(8):self.scores[k][sl]=a['s'+str(k)]
    def ix(self,q):
        return self.o+q[0],self.o+q[1]
    def val(self,key):
        x,y,k,_=key;v=float(self.scores[k][self.ix((x,y))])
        return v if np.isfinite(v) else None
    def edge(self,xy):
        # First unseen cells along 96 rays up to 60 grid cells. Corner ties share a range.
        gain=set()
        for ray in rays():
            for group in ray:
                pts=[(xy[0]+dx,xy[1]+dy) for dx,dy in group]
                if any(self.veto[self.ix(q)] for q in pts):break
                miss=[q for q in pts if not self.direct[self.ix(q)]]
                if miss:
                    gain.update(q for q in miss if not self.seen[self.ix(q)])
                    break
        return gain


@lru_cache(None)
def rays():
    out=[]
    for i in range(96):
        t=i*tau/96
        # Build crossing events by range, independently of the navigation iterator.
        events=[]
        for k,a in enumerate((cos(t),sin(t))):
            for n in range(60):
                if n+.5<=60*abs(a)+1.e-10:events.append(((n+.5)/abs(a),k,1 if a>0 else -1))
        events.sort();j=0;steps=[];u=[0,0]
        while j<len(events):
            z=j+1
            while z<len(events) and abs(events[z][0]-events[j][0])<1e-9:z+=1
            near=[]
            for _,k,d in events[j:z]:
                a=u.copy();a[k]+=d;near.append(tuple(a))
            if len(near)==2:steps.append(near)
            for _,k,d in events[j:z]:u[k]+=d
            steps.append([tuple(u)]);j=z
        out.append(steps)
    return out


def route(m,start,word):
    T=m.T;u=tuple(start);cells=set();gates=set()
    def continuous(s):return (s[0]*CELL,s[1]*CELL,T.TH[s[2]])
    path=[continuous(u)]
    for letter in word+'S':
        _,keys,needed=m.template(u[2],letter)
        cells.update((u[0]+i,u[1]+j) for i,j in needed)
        gates.update((u[0]+i,u[1]+j,k,z) for i,j,k,z in keys)
        if letter!='S':
            u=T.next_state(u,letter);path.append(continuous(u))
    ctrls=[];xy=[];p=(*path[0],start[3]);i=1
    while len(ctrls)<500:
        i,ds,da=command(p[:3],path,i);ctrls.append([ds,da])
        if i==len(path):break
        p=m.advance(p,(ds,da))
        if ds:xy.append((round(p[0]/CELL),round(p[1]/CELL)))
    require(len(ctrls)<500 and dist(p[:2],path[-1][:2])<1e-6 and
        abs(remainder(p[2]-path[-1][2],tau))<1e-6 and p[3]==u[3],'recorded word reconstruction')
    return dict(end=list(u),word=word,controls=ctrls,ticks=len(ctrls),origins=xy,points=path,
                cells=sorted(cells),gates=sorted(gates))


def assess(world,row):
    lost=[xy for xy in row['cells'] if not world.direct[world.ix(xy)]]
    vals=[world.val(k) for k in row['gates']]
    failed=[k for k,v in zip(row['gates'],vals) if v is None or v<k[-1]/100]
    return dict(support=len(row['cells']),missing=lost,failed=failed,ok=not lost and not failed,
                readers=[list(k)+[v] for k,v in zip(row['gates'],vals)])


def source():
    h=read(REF/'audit_summary.json')
    first=read(REF/'current/pair_path_ticks.json.gz')
    for row in (REF/'current/sealed.sha256').read_text().splitlines():
        sha,k=row.split()
        require(pin(REF/'current'/k)==sha,'sealed reports')
    for k,z in first['files'].items():require(pin(DATA/k)==z,'menu source')
    independent=read(REF/'independent.json.gz')
    require(independent['candidates_sha256']==pin(REF/'current/pair_path_ticks.json.gz') and
        [x['version'] for x in independent['cases']]==[1,85,196] and not independent['labels_used'],'same menu')
    menu=next(q for q in first['decisions'] if q['version']==196)
    witness=next(q for q in independent['cases'] if q['version']==196)['pairs'][0]
    summary=next(q for q in h['original'] if q['version']==196)
    require(summary['ticks']==[118,132] and summary['own']['added']==witness['added']==[0]
        and not menu['prior'] and menu['horizon']==150 and not menu['ingress'] and
        sum(q['origin']=='menu' for q in menu['pairs'])==1 and summary['extra_prediction']==witness['new_cells']
        and not witness['measurements_after_current'],'v196 scope')
    review=read(OUT/'indoor391_v31b_pair_path_ticks.json')
    require(review['source']==str(DATA) and all(pin(WS/k)==z for k,z in review['hashes'].items()),'checked original')
    frames=review['frames']
    traj=read(DATA/'feedback/trajectory.jsonl')
    s=traj[196]['source_status']
    require(s['stamp_ns']==TICK*196 and s['word']==frames[195]['word']==menu['word'] and s['grid_root']==menu['root']
            and s['measured_pose']==menu['measured'] and frames[195]['selected_v']==196,'v196 actual decision')
    source_menu=s['exploration_choice']['route_audit']['menu']['first']
    return frames,menu,witness,summary,source_menu


def issue(world,m,frames,menu,pair,summary,source_menu):
    root=menu['root'];alternatives={};proofs={}
    visible=lru_cache(None)(world.edge)
    def cover(origins):return set().union(*(visible(q) for q in set(origins)))
    short_words=('+FFFFFFFFF','+RRRRRRRRR')
    for j,tag in enumerate(('issued','opposite')):
        candidate=pair[tag];w=candidate['incoming']['word'];end=candidate['end']
        match=next(a for a in source_menu if a[1]==w and a[0]==end)
        entry=route(m,root,w);verified=assess(world,entry)
        require(entry['end']==end and verified['ok'] and entry['ticks']==match[3]==candidate['ticks']
            and not candidate['incoming']['prior_checks'] and candidate['common_remainder']==18
            and len(entry['origins'])==95,'given entry')
        pre=cover(entry['origins']+[tuple(root[:2])])
        require(len(pre)==candidate['baseline_prediction']==match[4]==255,'first unknown cells at dispatch')
        union=set();opts=[];n=0
        for direction,item in candidate['by_direction'].items():
            for trial in item['trials']:
                n+=1
                r=route(m,end,trial['word']);a=assess(world,r)
                require(a['ok']==trial['ok'],'given exit trial')
                if trial['word']==short_words[j]:
                    proofs[tag]=dict(**a,word=r['word'],ticks=r['ticks'],end=r['end'],points=r['points'])
                if not a['ok']:continue
                i=int(direction)
                require(trial['ticks']==r['ticks']<=18 and r['end']==trial['end'] and not trial['prior_checks'],
                    'given exit duration')
                gain=cover(r['origins'])-pre
                require(gain==set(map(tuple,trial['new_cells'])),'per-exit visible cell mismatch')
                union.update(gain)
                opts.append(dict(direction=i,end=r['end'],ticks=r['ticks'],word=r['word'],new=sorted(gain)))
        require(sorted(union)==list(map(tuple,candidate['union'])) and len(candidate['by_direction'])==15
            and [k['direction'] for k in opts]==candidate['opportunities'],'finite exits')
        alternatives[tag]=dict(end=end,entry_controls=entry['controls'],entry_word=w,entry_ticks=entry['ticks'],
            common_left=18,own_left=150-entry['ticks'],trial_count=n,origins=entry['origins'],
            union=sorted(union),options=opts,entry_path=entry['points'])
    a,b=alternatives.values();u,v=proofs.values()
    diff=next(i for i,(p,q) in enumerate(zip(a['entry_controls'],b['entry_controls']),1) if dist(p,q)>1e-7)
    require(diff==summary['first_diff_tick']==29 and a['origins']==b['origins'] and
        len(a['union'])==11 and len(b['union'])==15 and set(a['union'])<set(b['union'])
        and sorted(set(b['union'])-set(a['union']))==list(map(tuple,pair['new_cells'])),'prediction sets')
    require(u['failed']==[(*WITNESS,0,50)] and v['ok'] and u['support']==v['support']==766
        and not u['missing'] and len(u['readers'])==len(v['readers'])==12
        and u['ticks']==v['ticks']==14 and u['end'][:2]==v['end'][:2]==[272,-48],'different reader cells')
    return dict(alternatives=alternatives,east=proofs,extra=pair['new_cells'],first_control_difference=diff,
        common_prediction=255,root=root,menu=source_menu,geometry_key=menu['key'])


def cut_check(world,m,frame,dispatch,pair,row):
    """Only the supplied suffix and the originally enumerated exit words, before divergence."""
    x=row['v'];root=row['root']
    require(x==frame['v']<=224 and row['paid']==x-196 and row['remaining_horizon']==150-row['paid']
        and dist(row['measured'][:3],frame['pose'])<1e-7 and not row['partial_pivot'],'decision boundary')
    vis=lru_cache(None)(world.edge)
    def cover(points):return set().union(*(vis(q) for q in set(points)))
    pre=None;available=[]
    for i,k in enumerate(('issued','opposite')):
        entry=dispatch['alternatives'][k];old=entry['entry_controls'][row['paid']:]
        suffix=row['suffix'][i];route_now=route(m,root,suffix['word'])
        require(suffix['ok'] and route_now['end']==entry['end'] and assess(world,route_now)['ok']
            and suffix['proof']['prior_checks']==0 and dist(old[0],suffix['next_action'])<1e-7
            and len(old)==row['offered_suffix_ticks'][i]==route_now['ticks']
            and all(dist(a,b)<1e-7 for a,b in zip(route_now['controls'],old,strict=True)),
            'offered residual geometry')
        if not i:require(frame['word']==suffix['word'],'issued remainder')
        here=cover(route_now['origins']+[tuple(root[:2])])
        if i:require(pre==here,'same remaining translations')
        pre=here;opts=[]
        for heading,data in pair[k]['by_direction'].items():
            for t in data['trials']:
                r=route(m,entry['end'],t['word'])
                if r['ticks']>entry['own_left'] or not assess(world,r)['ok']:continue
                opts.append((int(heading),r['ticks'],cover(r['origins'])))
        available.append(opts)
    all_pre=cover(dispatch['alternatives']['issued']['origins']+[tuple(dispatch['root'][:2])])
    for field in ('common','own'):
        snap=row[field];dirs=[];unions=[]
        for opts,left in zip(available,snap['budget'],strict=True):
            dirs.append(sorted({d for d,t,_ in opts if t<=left}))
            unions.append(set().union(*(g for _,t,g in opts if t<=left)))
        orig,alt=unions
        require(dirs==snap['options'] and [len(q-pre) for q in unions]==snap['predicted'] and
            sorted(alt-orig-pre)==list(map(tuple,snap['new'])) and sorted(orig-alt-pre)==list(map(tuple,snap['removed']))
            and sorted(alt-orig-all_pre)==list(map(tuple,snap['new_full_prefix']))
            and sorted(orig-alt-all_pre)==list(map(tuple,snap['removed_full_prefix'])),'current finite-exit difference')
    return {k:row[k] for k in ('v','paid','remaining_horizon','measured','root','offered_suffix_ticks',
                'suffix','own','common','original_extra_measured')}


def run():
    m=geometry();frames,menu,witness,summary,offers=source()
    require(pin(REF/'DECISION_CHECK.md')=='78fb82754c5001681e0e35c03e7c14f970c7a74e75cc08b3e9f187dfb9df13fd','cut spec')
    cut=read(REF/'decision_cut.json.gz');note=read(REF/'cut_summary.json')
    rows=cut['cases'][-1]['versions']
    require(cut['through']==[1,85,224] and not cut['cases'][-1]['crossed_disagreement']
        and cut['sealed']['pair_path_ticks.json.gz']==pin(REF/'current/pair_path_ticks.json.gz')
        and [r['v'] for r in rows]==list(range(196,225)) and note['v196_original_east_restored']==203
        and note['v196_original_four_measured']==218,'last common map')
    archive=read(DATA/'consumer_cdr.json')['frames'];snapshots=[]
    world=Mission();dispatch=None;hits={};fresh={};scored={};score_history=[];later={}
    with ZipFile(DATA/'consumer_cdr.zip') as c:
        for v in range(1,315):
            ns=v*TICK;f=frames[v-1];item=archive[str(ns)]['/scout/ht']
            require(item['sha256']==f['ht_sha256'] and f['v']==v,'HT identity')
            ht,centre=grid(read_cdr(c,item,ns),ns,f['pose'])
            world.ingest(ht,centre)
            require(int(world.me.sum())==f['cells'],'history count')
            if v<196:continue
            if v==196:
                dispatch=issue(world,m,frames,menu,witness,summary,offers)
                require(centre==(168,0),'v196 centre')
                ext=(152,300,-87,15);l,r,b,t=ext
                sl=np.s_[l+500:r+501,b+500:t+501]
                crop=np.select([world.hard[sl],world.veto[sl],world.direct[sl]],[4,2,1],default=0).T[::-1]
                dispatch.update(map_rows=[''.join(map(str,q)) for q in crop],crop=ext,current_ht_last_x=centre[0]+120)
                east=route(m,menu['end'],dispatch['east']['issued']['word'])
                require(not any(world.me[world.ix(q)] for q in dispatch['extra']),'cells already observed')
            for xy in dispatch['extra']:
                if world.me[world.ix(xy)]:hits.setdefault(str(xy),v)
                ii,jj=(xy[h]+120-centre[h] for h in (0,1))
                if 0<=ii<241 and 0<=jj<241:
                    if ht['fresh'][ii,jj]:fresh.setdefault(str(xy),v)
                    if np.isfinite(ht['s0'][ii,jj]):scored.setdefault(str(xy),v)
            if v<=224:
                row=rows[v-196]
                require(sorted(hits)==sorted(str(z) for z in row['original_extra_measured']) and
                    f['ok'] and f['selected_v']==196 and
                    dist(f['pose'],row['measured'][:3])<1e-7 and all(z['ok'] for z in row['suffix']),
                    'common prefix evidence')
                if v in (196,203,218,224):snapshots.append(cut_check(world,m,f,dispatch,witness,row))
            k=world.ix(WITNESS)
            i,j=(WITNESS[h]+120-centre[h] for h in (0,1))
            score_history.append(dict(v=v,score=world.val((*WITNESS,0,50)),direct=bool(world.direct[k]),
                flags={k:bool(ht[k][i,j]) for k in ('me','fresh','ph','v','ob','hard','expired')},
                short_passes=assess(world,east)['ok']))
    later.update(first_measured=hits,first_fresh=fresh,first_scored=scored)
    require(sum(v<=224 for v in fresh.values())==2,'fresh vs seen')
    f=frames;issued=dispatch['alternatives']['issued']
    require(all(dist([z['outgoing']['ds'],z['outgoing']['da']],a)<1e-7 for z,a in
            zip(f[195:313],issued['entry_controls'],strict=True)),'actual entry sequence')
    actual=read(REF/'real_labels.json');follow=read(REF/'observed_recovery.json')
    label=next(q for q in actual['arms']['pair_path_ticks']['rows'] if q['version']==196)
    post=next(q for q in follow['results'] if q['start']==196)
    packet=read(REF/'observed_packet.json');point=next(q for q in packet['cells'] if q['xy']==list(WITNESS))
    endpoint=next(q for q in packet['actual_departures'] if q['start']==196)
    for xy in dispatch['extra']:
        record=next(q for q in packet['cells'] if q['xy']==xy)
        require([record['first_me'],record['first_fresh'],record['first_scored']]==
                [z.get(str(xy)) for z in (hits,fresh,scored)],'firsts in actual sensor window')
    require(note['decision_cut_new_cells_dispatches']==0 and note['decision_cut_new_endpoint_dispatches']==1
        and [q['issued'] for q in note['cases']]==[1,85,196] and
        all(not z['any_prediction_advantage_at_cut'] for z in note['cases']),'menu comparisons')
    dispatch.update(original_menu_checks=[dict(v=q['issued'],last=q['last'],
        extra_endpoint=q['any_endpoint_advantage_at_cut'],extra_prediction=q['any_prediction_advantage_at_cut'])
        for q in note['cases']])
    require(hits==post['first_measured'] and len(hits)==4 and max(hits.values())==218 and
        next(q['v'] for q in score_history if q['score'] is not None)==point['first_scored']==203 and
        next(q['v'] for q in score_history if q['short_passes'])==post['directions']['0'][0]['first_pass']==203 and
        next(q['v'] for q in score_history if q['flags']['fresh'])==point['first_fresh']==236 and
        all(point['at_start'][k]==v for k,v in score_history[0]['flags'].items()) and
        score_history[-1]['score']==point['at_arrival']['s0'] and score_history[-1]['short_passes'],'later packets')
    require(label['key']==menu['key'] and not follow['alternate_feedback_used'] and
        not actual['shadow_outcomes_assigned'] and label['physical_readback']==313 and
        label['confirmed_readback']==314 and not label['exit']['executed'] and
        f[312]['outgoing']['state']=='reached' and f[313]['selected_v']==314 and
        all(x['outgoing']['kind']=='right' for x in f[313:323]) and
        f[323]['outgoing']['kind']=='forward' and dist(f[324]['pose'],[10.52,-1.96,-pi/2])<1e-7 and
        f[324]['cells']-f[323]['cells']==91 and endpoint['first_translation_readback']==325 and
        not endpoint['any_later_east_endpoint_readback'] and
        min(dist(z['pose'][:2],[10.88,-1.92]) for z in f[313:])>.001,'observed departure only')
    east_deny=next(z for z in read(REF/'full_gates.json.gz')['directions']
                   if z['arm']=='pair_path_ticks' and z['v']==196 and z['direction']==0)
    require(east_deny['key']==menu['key'] and east_deny['trials'][0]['issues']==dict(no_score=1)
            and east_deny['trials'][0]['word']==east['word'],'complete gate evidence')
    later.update(history=score_history,actual=label,packet_departure=endpoint,actual_poses=[
        dict(v=q['v'],pose=q['pose'],cells=q['cells'],outgoing=q['outgoing']) for q in f[195:]])
    result=dict(scope='Registered finite menu. Counterfactuals end on map 196. Actual observations shown separately.',
        source_sha256=SOURCES,decision=dispatch,through_last_common_map=snapshots,actual=later)
    write(OUT/(NAME+'.json'),result)
    print(hits,score_history[0],score_history[7],score_history[-1],flush=True)

if __name__=='__main__':run()
