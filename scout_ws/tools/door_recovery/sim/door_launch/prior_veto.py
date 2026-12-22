"""Offline-only check on measured Indoor data. No DDS context, GPU or controller."""
from pathlib import Path
import hashlib
import json
import sqlite3

from grid_map_msgs.msg import GridMap
from rclpy.serialization import deserialize_message
from scout_navigation.messages import decode_grid
from scout_navigation.terrain import Mission
from scout_navigation.engine import quantize
import scout_navigation.storage as storage
import scout_navigation.terrain as terrain

here=Path(__file__).resolve().parent
source=here.parent/'indoor_farwirecmu01'
nav={r['result']['stamp_ns']:r['result'] for r in map(json.loads,(source/'audit.jsonl').read_text().splitlines())
     if r['topic']=='navigation_status'}
m=None
reports=[]
db,=(source/'observations').glob('*.db3')
with sqlite3.connect(db.as_uri()+'?mode=ro&immutable=1',uri=True) as db:
    for raw, in db.execute("SELECT data FROM messages JOIN topics ON topics.id=messages.topic_id WHERE topics.name='/scout/ht' ORDER BY messages.id"):
        packet=decode_grid(deserialize_message(raw, GridMap))
        r=nav[packet['ns']]
        root=(*quantize(r['measured_pose'][:3]),r['measured_pose'][3])
        if m is None:
            m=Mission('prior_veto_check', root, sim_prior=True, start_xy=(0.,0.))
        m.ingest_ht(packet,task=m.task,parent=m.version,root=root)
        assert m.version==r['version'] and len(m.measured_seen)==r['measured_cells']
        assert len(m.prior)==r['prior_cells'] and len(m.veto)==r['veto']
        veto=set(m.veto).intersection(m.prior)
        hard=set(m.hard).intersection(m.prior)
        assert hard.issubset(veto)
        assert not any(x in m.layer.support for x in veto)
        sample=min(hard,key=lambda p:(p[0]**2+p[1]**2,p)) if hard else None
        why=m.layer.why((*sample,0,0),'S') if sample else None
        assert not sample or why[0]=='obstacle'
        reports.append(dict(version=m.version,veto_inside=len(veto),hard_inside=len(hard),
                            in_support=0,nearest_hard_ij=sample,stationary_body_veto=why))
assert len(reports)==len(nav) and any(r['hard_inside'] for r in reports)
result=dict(source='indoor_farwirecmu01/observations',scope='Offline ingestion of recorded real simulator HT on the current navigation layer. No trajectory generation. Counts are frame events, not unique footprint coverage.',
            source_sha256={k.__name__:hashlib.sha256(Path(k.__file__).read_bytes()).hexdigest() for k in [storage,terrain]},
            frames=len(reports),prior_cells=len(m.prior),max_hard_in_prior=max(r['hard_inside'] for r in reports),
            max_veto_in_prior=max(r['veto_inside'] for r in reports),veto_reenabled=0,frames_checked=reports)
(here/'prior_veto.json').write_text(json.dumps(result,indent=2)+'\n')
print({k:v for k,v in result.items() if k!='frames_checked'})
print(reports[0],reports[-1])
