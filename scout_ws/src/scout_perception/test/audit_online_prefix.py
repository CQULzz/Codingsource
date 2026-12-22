"""Compare independent subscriber hashes and saved maps over identical feedback only."""
import gzip
from hashlib import sha256
import json
from pathlib import Path

from grid_map_msgs.msg import GridMap
import numpy as np
from rclpy.serialization import serialize_message, deserialize_message
from scout_perception.check_plane import samples
from scout_perception.messages import grid


def report():
    base=Path('evidence/garage')
    source=list(samples(base/'nav36_02/sample/sample_0.db3'))
    root=Path('evidence/perception')
    reference=[json.loads(line) for line in (base/'nav36_02/trajectory.jsonl').read_text().splitlines()]
    result={}
    for arm,run in [('nav36_before','nav36_02'),('nav36_after','nav36_03')]:
        folder=base/run
        feedback=[json.loads(line) for line in (folder/'trajectory.jsonl').read_text().splitlines()]
        published=[j for line in (folder/'navigation.jsonl').read_text().splitlines()
                   if (j:=json.loads(line))['topic']=='ht']
        if len(source)!=20 or min(len(feedback),len(published),len(reference))<len(source):
            raise ValueError('missing feedback or map')
        rows=[]
        for n,((ns,batch),fb,msg,original) in enumerate(zip(source,feedback,published,reference),1):
            with np.load(root/arm/f'frame_{n:04}.npz') as p:
                if int(p['ns'])!=ns or ns!=fb['stamp_ns'] or ns!=msg['stamp_ns']:
                    raise ValueError('different frame stamp')
                local=grid(batch['points'].header,p)
            raw=sha256(batch['points'].data).hexdigest()
            if raw!=original['cloud_sha256']:
                raise ValueError('source scan mismatch')
            same=raw==fb['cloud_sha256'] and all(fb[key]==original[key] for key in
                   ('odom_xyz','odom_xyzw','signed_m','turn_rad'))
            digest=sha256(serialize_message(local)).hexdigest()
            line=dict(frame=n,same_input=same,offline_serialized_sha=digest,
                      online_serialized_sha=msg['ht_sha256'],byte_equal=digest==msg['ht_sha256'])
            if n in (17,18):
                encoded=gzip.decompress((folder/f'ht_{ns}.cdr.gz').read_bytes())
                if sha256(encoded).hexdigest()!=msg['ht_sha256']:
                    raise ValueError('archived CDR hash')
                actual=deserialize_message(encoded,GridMap)
                match=[k for k,x,y in zip(local.layers,local.data,actual.data)
                       if x.layout==y.layout and np.array_equal(x.data,y.data,equal_nan=True)]
                if len(match)!=20 or actual.header!=local.header or actual.info!=local.info or actual.layers!=local.layers:
                    raise ValueError('different archived layer, header or geometry')
                line['matching_layers']=match
            rows.append(line)
        prefix=next((i for i,row in enumerate(rows) if not row['same_input']),len(rows))
        if prefix!=(20 if arm=='nav36_before' else 18) or not all(r['byte_equal'] for r in rows[:prefix]):
            raise ValueError('online/offline prefix mismatch')
        result[arm]=dict(run=run,equal_input_prefix=prefix,matched_serialized_maps=prefix,
                         first_changed_input=prefix+1 if prefix<len(rows) else None,frames=rows)
    return result


if __name__=='__main__':
    print(json.dumps(report(),indent=2,allow_nan=False))
