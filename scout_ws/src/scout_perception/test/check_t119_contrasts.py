"""Independent negative controls for the T119 aging diagnostic. No inference or map updates."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
from zipfile import ZipFile
import gzip
import json

import numpy as np
from scipy.ndimage import distance_transform_edt
from grid_map_msgs.msg import GridMap
from rclpy.serialization import deserialize_message
from scout_navigation.messages import decode_grid
from audit_door_strip import load, masks, require, file_hash, ROOT

BASE = Path('/mnt/data/scout_research_20261219')
REAL = BASE/'real86.3mx6dmo1'
AUDIT = BASE/'audit86.1Bg4co6u'


def grid(raw, digest, ns):
    require(sha256(raw).hexdigest()==digest,'HT identity')
    p=decode_grid(deserialize_message(raw,GridMap))
    require(p['ns']==ns,'time identity')
    return p


def origin(p):
    return 120+np.rint(np.asarray(p['xy'][:2])/.04).astype(int)


def garage():
    out=[]
    for profile in ('progress','probe'):
        folder=Path(f'evidence/garage/grade10_down_{profile}_01')
        ix=json.loads((folder/'context_cdr.json').read_text())
        for rec in ix['frames']:
            n=rec['version']
            if n not in (144,145,146):
                continue
            ns=n*100000000
            file=folder/f'ht_{ns}.cdr.gz'
            require(file_hash(file)==rec['archive_sha256'],'garage HT zip')
            p=grid(gzip.decompress(file.read_bytes()),rec['grid_cdr_sha256'],ns)
            o=origin(p)
            require((o-120).tolist()==rec['centre'],'wrong garage centre')
            rows=[]
            for y in range(255,263):
                i,j=o-[0,y]
                s=p['s'][2,i,j]
                require(0<=j<31,'only partial halo expected')
                rows.append(dict(y=y,edge_distance=int(j),score=float(s) if np.isfinite(s) else None,
                                 **{k:bool(p[k][i,j]) for k in ('me','v','expired','fresh','hard','ob')}))
            out.append(dict(profile=profile,n=n,center=rec['centre'],status=rec['status'],
                            ht_sha256=rec['grid_cdr_sha256'],readers=rows))
    require(len(out)==6 and all(out[i]['ht_sha256']==out[i+3]['ht_sha256'] for i in (0,1)), 'garage pair')
    return out


def age_mask(history, x, y):
    # A lower bound only: any cell continuously measured in these 22 old maps
    # and without a fresh flag on every one of them is at least 22 updates old.
    xx,yy=np.indices((51,51))
    xx+=x-25
    yy+=y-25
    old=np.ones_like(xx,bool)
    for p in history:
        a,b=origin(p)
        i,j=a-xx,b-yy
        shown=(i>=0)&(j>=0)&(i<=240)&(j<=240)
        i,j=i.clip(0,240),j.clip(0,240)
        old &= shown & p['me'][i,j] & ~p['fresh'][i,j]
    return int(old.sum())


def sensor():
    d=ROOT/'indoor_door_sensor01'
    m=json.loads((d/'rejection_cdr.json').read_text())
    require(file_hash(d/'rejection_cdr.zip')==m['sha256'],'sensor archive')
    rows=[]
    history=[]
    with ZipFile(d/'rejection_cdr.zip') as z:
        for n in range(698,722):
            p,o,_=load(z,m,n)
            history.append(p)
            if n<719:
                continue
            source,_=masks(p)
            near=distance_transform_edt(~source)*.04<=.25
            for x,y in [(32,354),(31,360)]:
                i,j=o-[x,y]
                require(min(i,j,240-i,240-j)>=31,'unpublished halo')
                w=np.s_[i-25:i+26,j-25:j+26]
                s=p['s'][6,i,j]
                rows.append(dict(n=n,reader=[x,y,6],score=float(s) if np.isfinite(s) else None,
                              far=int((~near[w]).sum()), expired=int(p['expired'][w].sum()),
                              age22_lower_bound_cells=age_mask(history[-22:],x,y),
                              **{k:bool(p[k][i,j]) for k in ('me','v','ob','hard')}))
    return dict(archive=m['sha256'],rows=rows)


def real():
    ix=REAL/'frames.jsonl'
    meta=json.loads((AUDIT/'verified.json').read_text())
    require(file_hash(ix)==meta['index_sha256'],'real target archive changed')
    records=list(map(json.loads,ix.read_text().splitlines()))
    window=[]
    for n in range(177,200):
        item=records[n-1]
        require(item['frame']==n,'frame number')
        window.append(grid((REAL/'frames'/f'{n:04}'/'ht.cdr').read_bytes(),
                           item['sha256']['ht'],item['ns']))
    history=window[:-1]
    summary=json.loads((AUDIT/'context.json').read_text())
    rows=[]
    for r in summary['rows']:
        x,y,k,limit=r['gate']
        s=[]
        for p in window[-2:]:
            a,b=origin(p)-[x,y]
            require(p['me'][a,b] and p['v'][a,b] and not p['ob'][a,b],'gate no longer usable')
            s.append(float(p['s'][k,a,b]))
        require(s==[r['initial'],r['later']] and s[0]>=limit/100,'unexpected scores')
        rows.append(dict(gate=r['gate'],scores=s,margin=s[0]-limit/100,
                         lost=s[1]<limit/100,age22_lower_bound_cells=age_mask(history,x,y)))
    require(len(rows)==116 and len(set(tuple(r['gate']) for r in rows))==116, 'readers changed')
    return dict(index_sha256=file_hash(ix),table_sha256=file_hash(AUDIT/'context.json'),
                cycle_ns=records[198]['ns']-records[197]['ns'],rows=rows)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    result=dict(garage=garage(),sensor=sensor(),real=real())
    with args.out.open('x') as f:
        json.dump(result,f,allow_nan=False,separators=(',',':'))
    for r in result['garage']:
        print(r['profile'],r['n'],r['center'],[x['score'] for x in r['readers']])
    print(result['sensor']['rows'])
    for lost in (True,False):
        group=[r for r in result['real']['rows'] if r['lost']==lost]
        print(lost,len(group),'positive age',sum(r['age22_lower_bound_cells']>0 for r in group),
              'margin >.15',sum(r['margin']>.15 for r in group),'max margin',max(r['margin'] for r in group))
