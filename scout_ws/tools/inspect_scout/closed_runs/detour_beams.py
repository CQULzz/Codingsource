"""Only the two released Indoor30 logs. Compare an independently frozen
30-command forecast to the new receipts, original HT and supplied endpoint
reconstruction. No ray casting, no inferred unknowns, no re-planning.
"""
import json, csv, math
from pathlib import Path
from plot_common import digest, need, check, HERE, PRED, NAV, E
from detour_read import NEW, TICK, page, grid, ingest_packets
BEAM=E/'perception/detour_accept_v1/beams.json'
def read():
    check(NAV/'final01.sha256','9a58e670d3143d13a5591e2d377aa231186e5886e7f265ef30c69b6a62e914b8')
    check(PRED/'SEALED.sha256','0a0e6dae6cb38e1a79a6ef0b3c5d8fae02ae18a205595f8998f360392cba947d')
    inputs={BEAM:'51d0bf250628274312767d25cb6470f6c2d015ee554ec8eb3d4bd8537ef51a10',
            HERE/'detour_data.json':'910765d5e916cfb0da82e0069a415278470e11c2090a71305476d2fa1f981d2d'}
    for f,h in inputs.items():need(digest(f)==h,'frozen '+f.name)
    data=json.loads((HERE/'detour_data.json').read_bytes())
    traj=NEW/'sim/trajectory.jsonl';arr=NEW/'arrival.jsonl'
    need(digest(traj)==data['new']['trajectory_sha'] and digest(arr)==data['new']['arrival_sha'],'source files')
    trajrows=list(map(json.loads,traj.open()))
    ht={r['version']:r for r in map(json.loads,arr.open()) if r['topic']=='ht' and 380<=r['version']<=410}
    f=json.loads((PRED/'freeze.json').read_bytes());ticks=json.loads((NAV/'ticks01.json').read_bytes())
    b=json.loads(BEAM.read_bytes())
    need(f['controls']==digest(NAV/'ticks01.json') and ticks['executed'] is False and ticks['v']==380 and
        ticks['period_s']==.1 and ticks['word']==data['first_plan_new']['word'] and len(ticks['ticks'])==30
        and b['table'] in f['inputs'].values() and len(ht)==31,'identities')
    actual=data['new_frames']
    errors=[]
    for i,q in enumerate(ticks['ticks'],1):
        a,r=actual[78+i:80+i]
        need(q['tick']==i and a['v']==379+i and r['v']==380+i,'source/readback pairing')
        err=[math.dist(q['from_pose'][:3],a['pose']),math.dist(q['to_pose'][:3],r['pose']),
             math.dist([q['signed_m'],q['turn_rad']],a['command'])]
        need(max(err)<1.e-8,'departure from fixed sequence')
        errors.append(err)
    cells=[tuple(r['cell']) for r in f['groups']['conditional_detour']]
    need(len(set(cells))==len(cells)==14 and len(b['rows'])==31*14 and len(b['checks'])==31,'exhaustive shape')
    hits={(r['v'],tuple(r['cell'])):r['ids'] for r in b['rows']}
    need(set(hits)=={(v,q) for v in range(380,411) for q in cells},'reconstruction keys')
    frozen={}
    for r in csv.DictReader((PRED/'windows.csv').open()):
        if r['cohort']!='conditional_detour':continue
        v=int(r['v']);key=(v,(int(r['x']),int(r['y'])));ids=list(map(int,r['ids'].split()))
        need(key not in frozen and int(r['tick'])==v-380 and int(r['origin_v'])==380 and
             int(r['n_rays'])==len(set(ids))==len(ids) and bool(int(r['possible']))==bool(ids),'frozen row')
        frozen[key]=ids
    need(set(frozen)=={(v,q) for v in range(381,411) for q in cells},'forecast keys')
    obs=[]
    for v,c in enumerate(b['checks'],380):
        raw=trajrows[v-1]
        need(c['v']==v and raw['stamp_ns']==v*TICK and c['points']==c['expected_points']==raw['points'] and
             c['raw_sha256']==c['cpu_sha256']==raw['cloud_sha256'],'reconstruction digest')
        buf,_,refs=ingest_packets({'ht':[ht[v]]},v*TICK,ROOT=NEW)
        anchor=data['new_window'][v-379]
        a,cen=grid(buf['ht'],v*TICK,actual[v-301]['pose'])
        need(anchor['ht']==refs['ht'][0] and list(cen)==anchor['anchor'],'matched archive')
        used=set()
        for xy in cells:
            x=page(v,a,cen,xy);need(x is not None,'all tested keys published')
            ids=hits[v,xy];predicted=frozen.get((v,xy))
            need(len(set(ids))==len(ids) and not used.intersection(ids) and
                all(type(j)==int and 0<=j<57600 for j in ids),'unique endpoints')
            used.update(ids)
            for k in ('A','B','K'):
                if list(xy)==anchor['cells'][k]['xy']:
                    need(all(x[l]==anchor['cells'][k][l] for l in ('h','bits','scores')),'local coordinates')
            obs.append(dict(v=v,cell=xy,predicted=predicted,reconstructed=ids,ht_bits=x['bits'],
                ht_fresh=x['bits'][5]=='1',s2=x['scores'][2]))
    scored=[r for r in obs if r['predicted'] is not None]
    actual_positive=[r for r in scored if r['reconstructed']]
    A,B,K=(94,-19),(94,-18),(94,-12)
    need(all(not hits[380,c] for c in (A,B,K)) and
         all(r['predicted']==r['reconstructed'] and bool(r['predicted'])==r['ht_fresh'] for r in scored)
         and len(scored)==420 and len(actual_positive)==22 and sum(len(r['reconstructed']) for r in scored)==82,
         'measured comparison')
    need([[len(hits[v,c]) for v in range(381,411)] for c in (A,B,K)]==
         [[0]*26+[6,3,0,0],[0]*26+[3,6,0,0],[0]*30],'A B K counts')
    for v in (407,408):
        need(math.dist(actual[v-301]['pose'][:2],[7.68,-.96])<1e-8 and actual[v-302]['command']==[0,-.12],
             'turn only')
    return dict(scope='Released detour01, fixed cohort only. The scan data is supplied native reconstruction, not stored raw points.',
        sha256={str(p):digest(p) for p in [*inputs,arr,traj,PRED/'windows.csv',PRED/'freeze.json',NAV/'ticks01.json']},
        checks=b['checks'],identical_commands_and_poses=30,max_pose_command_vector_error=max(max(z) for z in errors),
        sample_count=420,positive=22,empty=398,endpoint_count=82,ht_fresh_agree=420,exact_id_lists=420,
        cells=cells,rows=obs)
if __name__=='__main__':
    out=read()
    (HERE/'detour_beams.json').write_text(json.dumps(out,ensure_ascii=False,separators=(',',':'),allow_nan=False)+'\n')
    print({k:v for k,v in out.items() if k not in ('checks','rows','sha256')})
