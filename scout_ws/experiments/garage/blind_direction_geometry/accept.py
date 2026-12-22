"""Read only the two specifically approved blind inputs. No geometric trials."""
from pathlib import Path
from collections import Counter,defaultdict
from hashlib import sha256
import json,math,sys
HERE=Path(__file__).resolve().parent
WS=HERE.parents[2]
E=WS/'evidence/garage/blind_direction_geometry_01'
B=WS/'evidence/perception/directional_geometry_v1/blind'
QSHA='ca18481795a9018143ba6d21b8186fed62049aa91fb00f67e99c19587d00c039'
SSHA='6fcec85dcb9d52f3cff511b95dd8abf76fd609e91a82f02765b4740bb50d52ff'
Z={'indoor':-.005843221999999981,'tunnel':-.008070100000125202}
D=((1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1),(0,-1),(1,-1))
def need(b,s):
    if not b: raise ValueError(s)
def digest(p):return sha256(p.read_bytes()).hexdigest()
def unique(pairs):
    d=dict(pairs);need(len(d)==len(pairs),'duplicate field')
    return d
def check():
    for m in ('CONTRACT.sha256','REGISTRATION.sha256','GEOMETRY.sha256'):
        for line in (E/m).read_text().splitlines():
            h,k=line.split('  ');p=E/k
            need(digest(p)==h,p)
    for name in ['queries.jsonl','summary.json']:
        need(not (B/name).is_symlink() and (B/name).resolve()==B/name,'not a local blind file')
    q=(B/'queries.jsonl').read_bytes();s=(B/'summary.json').read_bytes()
    need(sha256(q).hexdigest()==QSHA and sha256(s).hexdigest()==SSHA,'blind signature')
    meta=json.loads(s,object_pairs_hook=unique)
    need(meta['sha256']==QSHA and meta['world']=='map' and meta['grid_m']==.04 and meta['head']=='theta_rad=k*pi/4, +x counterclockwise' and meta['step']=='F displacement=(dx,dy)*grid_m','contract')
    phase={};ids=defaultdict(set);counts=Counter();nk=Counter();physical=set();maxdiff=0.;last=0
    for num,raw in enumerate(q.splitlines(),1):
        r=json.loads(raw,object_pairs_hook=unique)
        need(set(r)==set('scene version cx cy k dx dy base_z_m'.split()),('fields',num))
        n,v,i,j,k,a,b,z=[r[x] for x in 'scene version cx cy k dx dy base_z_m'.split()]
        need(n in Z and all(type(x) is int for x in (v,i,j,k,a,b)) and v>0 and k in range(8) and D[k]==(a,b),'index or motion')
        need(type(z) is float and math.isfinite(z) and abs(z-Z[n])<=1e-8,'model height')
        maxdiff=max(maxdiff,abs(z-Z[n]))
        # The contract fixes the spacing, not the residue of each moving window.
        need(phase.setdefault((n,v),(i%8,j%8))==(i%8,j%8),('inconsistent page spacing',num))
        key=n,v,i,j
        need(k not in ids[key],('repeated direction',num))
        ids[key].add(k);physical.add((n,i,j));counts[n,v]+=1;nk[k]+=1;last=num
    need(last==meta['motions']==29224 and len(ids)==meta['centers']==3653 and all(len(ks)==8 for ks in ids.values()),'eight-way coverage')
    rows=[]
    for page in meta['versions']:
        n,v=page['scene'],page['version']
        need(page['base_z_m']==Z[n] and page['motions']==counts[n,v]==8*page['centers'],'page totals')
        rows.append(dict(scene=n,version=v,centres=counts[n,v]//8,actions=counts[n,v],world_grid_phase_mod8=phase[n,v]))
    need(len(rows)==len(counts)==10 and len(set((r['scene'],r['version']) for r in rows))==10 and Counter(x[0] for x in counts)=={'indoor':5,'tunnel':5},'pages')
    return dict(scope='admission only, no geometry computation, scores or planner results',admitted=True,
        queries_sha256=QSHA,summary_sha256=SSHA,read_only_blind_inputs=[str(B/name) for name in ['queries.jsonl','summary.json']],
        centres=len(ids),actions=last,per_k=nk,summary=rows,zero_based_heading=True,id='one-based JSONL line number',
        unique_scene_centre=len(physical),unique_scene_centre_heading=len(physical)*8,
        repeated_geometry_rows=last-len(physical)*8,scene_summary={n:dict(pages=sum(k[0]==n for k in counts),
        centres=sum(v//8 for k,v in counts.items() if k[0]==n),unique_centres=sum(k[0]==n for k in physical),
        actions=sum(v for k,v in counts.items() if k[0]==n),base_z_m=Z[n]) for n in Z},
        incomplete_centres=0,duplicate_within_page=0,off_stride_centres=0,max_z_error_m=maxdiff,
        sensor_direct_and_odom_alignment='producer claim, not read by geometry verifier',
        geometric_verdicts_computed=0,geometry_inputs_manifest=digest(E/'GEOMETRY.sha256'),contract=digest(E/'CONTRACT.sha256'))
if __name__=='__main__':print(json.dumps(check(),ensure_ascii=False,sort_keys=True,indent=2,allow_nan=False))
