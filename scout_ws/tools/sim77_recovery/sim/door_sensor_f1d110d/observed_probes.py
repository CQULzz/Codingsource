"""Check what each recorded probe actually revealed. This script has no planning or device I/O."""
from hashlib import sha256
import json
from math import cos,sin,dist,isfinite,remainder,tau
from pathlib import Path
import sys
from zipfile import ZipFile

from grid_map_msgs.msg import GridMap
from rclpy.serialization import deserialize_message
from scout_navigation.messages import decode_grid

DT=100000000


def unpack(db,parts):
    meta=parts['/scout/ht']
    b=db.read(meta['name'])
    assert sha256(b).hexdigest()==meta['sha256']
    return decode_grid(deserialize_message(b,GridMap))


def cell(p,key):
    x,y=key[:2]
    i,j=[round(a/.04)+120-b for a,b in zip(p['xy'],(x,y))]
    if not 0<=i<241 or not 0<=j<241:
        return dict(in_crop=False)
    out={k:bool(p[k][i,j]) for k in ('me','fresh','hard','ob','ph','v','expired')}
    out['in_crop']=True
    out['scored']=out['v'] and out['ph'] and not out['ob']
    if len(key)==3 and out['scored']:
        value=float(p['s'][key[2],i,j])
        assert isfinite(value)
        out['score']=value
    return out


def audit(folder):
    a=json.loads((folder/'rejection_cdr.json').read_text())
    h=json.loads((folder/'integrity.json').read_text())
    assert h['all_file_hashes_match'] and h['every_raw_message_sha256_and_stamp_checked']
    rows=list(map(json.loads,(folder/'trajectory.jsonl').open()))
    nav=[r.get('source_status') for r in rows[1:]]
    picks=[(v,r) for v,r in enumerate(nav,1) if r and r['status']!='revalidated']
    probes=[]
    with ZipFile(folder/'rejection_cdr.zip') as db:
        for ix,(v,r) in enumerate(picks):
            if not (r.get('ok') and r.get('prefix_source') in ('direction_probe','sensor_probe') and r.get('probe_proof')):
                continue
            proof=r['probe_proof']
            assert v==proof['version']==r['version']
            next_v=picks[ix+1][0] if ix+1<len(picks) else None
            last=next_v or len(rows)
            aim=r['intermediate_target']
            reader=tuple(proof['missing_reader'])
            predicted=[tuple(x) for x in proof.get('predicted_first_unknown',[])]
            assert len(reader)==3 and aim and len(set(predicted))==len(predicted)
            cells={k:dict(key=k,at_choice=None,first_after_measured=None,first_after_fresh=None,
                        first_after_scored=None,first_after_hard=None) for k in (reader,*predicted)}
            moved=0.
            turned=0.
            first_arrival=None
            gaps=[]
            sample_missing=[]
            through=0
            for j in range(v,last+1):
                now=rows[j-1]
                assert now['stamp_ns']==j*DT
                if j>v:
                    moved+=abs(now['signed_m'])
                    turned+=abs(now['turn_rad'])
                    if (first_arrival is None and dist(aim[:2],now['odom_xyyaw'][:2])<1.e-6
                       and abs(remainder(aim[2]-now['yaw'],tau))<1.e-6):
                        first_arrival=j
                if j>len(nav) or nav[j-1] is None or str(j*DT) not in a['frames']:
                    gaps.append(j)
                    continue
                p=unpack(db,a['frames'][str(j*DT)])
                assert p['ns']==j*DT==nav[j-1]['stamp_ns']
                through=j
                for key,info in cells.items():
                    obs=cell(p,key)
                    if j==v:
                        info['at_choice']=obs
                    elif not obs['in_crop']:
                        sample_missing.append(dict(version=j,key=key))
                    else:
                        for metric,flag in [('measured','me'),('fresh','fresh'),('scored','scored'),('hard','hard')]:
                            field='first_after_'+metric
                            if obs[flag] and info[field] is None:
                                info[field]=dict(version=j,sample=obs)
            probes.append(dict(version=v,kind=r['prefix_source'],target=aim,next_choice=next_v,
                through_entity=last,last_observation=through,missing=gaps,outside_crop=sample_missing,
                first_entity_at_target=first_arrival,travelled_m=moved,rotated_rad=turned,
                last_entity=rows[last-1]['odom_xyyaw'],missing_reader=cells[reader],
                predicted_first_unknown=[cells[k] for k in predicted],
                predicted_is_reader=reader[:2] in predicted,probe_proof_sha256=sha256(
                    json.dumps(proof,sort_keys=True,separators=(',',':')).encode()).hexdigest()))
    return dict(trial=folder.name,probes=probes,archive_sha256=a['sha256'],
        scope='Source version through next fresh decision inclusive. First hits after selection are local, not lifetime gains. A valid new score does not clear a previously latched low score. Missing and out-of-crop samples are not evidence of no return.')


if __name__=='__main__':
    print(json.dumps(audit(Path(sys.argv[1]).resolve()),indent=2,allow_nan=False))
