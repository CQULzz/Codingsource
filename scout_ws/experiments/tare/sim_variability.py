"""Summarize simultaneous observations, native callbacks and earliest differences without causal claims."""
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]/'evidence/tare'
CASES = [('sim_cpu82_01','sim_turn64_01'),('sim_repeat10_01_a','sim_repeat10_01_b'),
         ('sim_repeat10_02_a','sim_repeat10_02_b')]


def load(label):
    folder = ROOT/label
    native = defaultdict(dict)
    order = defaultdict(list)
    for row in map(json.loads,(folder/'native.jsonl').read_text().splitlines()):
        i,k = row['index'],row['event']
        if not i:
            continue
        if k in native[i]:
            raise ValueError('duplicate event')
        native[i][k] = row
        order[i].append(k)
    plans = {r['index']:r for r in map(json.loads,(folder/'decisions.jsonl').read_text().splitlines())}
    digests = {f:sha256((folder/f).read_bytes()).hexdigest() for f in ('native.jsonl','decisions.jsonl')}
    return native,order,plans,digests


def compare(left,right):
    a,ao,ap,ah = load(left)
    b,bo,bp,bh = load(right)
    n = min(len(a),len(b))
    rows = list(range(1,n+1))
    if any(set(p)!=set(range(1,len(p)+1)) for p in [a,b,ap,bp]):
        raise ValueError('missing frame')
    keys = ['F','wire','registered_sha256','start_twist','axis_xyz','source_ns','cloud_sha256']
    first = next((i for i in rows if any(a[i]['input'][k]!=b[i]['input'][k] for k in keys)),n+1)
    h = list(range(1,first))
    def mismatch(topic,key):
        if any(key not in data[i][topic] for i in h for data in (a,b)):
            return None
        return [i for i in h if a[i][topic][key]!=b[i][topic][key]]
    terrain = {}
    for topic in ('terrain_map','terrain_map_ext'):
        terrain[topic] = {key:mismatch(topic,key) for key in ('data_sha256','xyzi_sha256',
                          'collision_xyz_sha256','points','collision_points')}
        terrain[topic]['counts'] = [[i,a[i][topic]['points'],b[i][topic]['points']]
                                    for i in terrain[topic]['points']]
    return dict(left=left,right=right,hashes=[ah,bh],compared=n,common_native_input_prefix=first-1,
                first_different_ht=next((i for i in rows if ap[i]['ht_sha256']!=bp[i]['ht_sha256']),None),
                first_different_cdr=next((i for i in rows if ap[i]['cdr_sha256']!=bp[i]['cdr_sha256']),None),
                same_prefix_terrain=terrain,
                terrain_order_changes=[i for i in h if
                    (ao[i].index('terrain_map')<ao[i].index('terrain_map_ext')) !=
                    (bo[i].index('terrain_map')<bo[i].index('terrain_map_ext'))],
                groups=[dict(index=i,receipt_order=[ao[i],bo[i]],
                             sensor_xyz=[a[i]['way_point']['xyz'],b[i]['way_point']['xyz']],
                             same_waypoint=a[i]['way_point']['xyz']==b[i]['way_point']['xyz'],
                             goals=[ap[i]['tare']['goal'],bp[i]['tare']['goal']],
                             same_first_segment=ap[i]['path'][:2]==bp[i]['path'][:2])
                        for i in h if i%5==0])


if __name__=='__main__':
    print(json.dumps(dict(scope='Compare only available native prefixes. Null means not recorded. '
                          'Bridge callback order cannot establish planner callback order or a cause.',
                          pairs=[compare(*pair) for pair in CASES]),allow_nan=False,indent=2))
