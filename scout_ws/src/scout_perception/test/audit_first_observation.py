"""Audit saved, paired Garage GPU outputs and existing ROS grids without starting ROS."""
from hashlib import sha256
import gzip
import json
from pathlib import Path

from grid_map_msgs.msg import GridMap
import numpy as np
from rclpy.serialization import deserialize_message
from scout_navigation.engine import Engine, swept_cells
from scout_perception.bag import matrix, time_ns
from scout_perception.check_plane import samples
from scout_perception.messages import grid

OUT = Path('evidence/perception')
RUN = Path('evidence/garage/nav36_02')
GOAL = (0., 3.6, np.pi/2)
FOOTPRINT = np.array(sorted(swept_cells([GOAL], '')))


def require(ok, label):
    if not ok:
        raise ValueError(label)


def logs(stem, size):
    info, *rows = map(json.loads,(OUT/(stem+'.jsonl')).read_text().splitlines())
    require(len(rows)==size and all(r['frame']==n for n,r in enumerate(rows,1)),stem+' length')
    return info, rows


def grid_check(ns, packet):
    message = deserialize_message(gzip.decompress((RUN/f'ht_{ns}.cdr.gz').read_bytes()),GridMap)
    require(time_ns(message)==ns and message.header.frame_id=='map','archived header')
    replay = grid(message.header,packet)
    require(replay.layers==message.layers and replay.info==message.info and
            replay.basic_layers==message.basic_layers and len(message.data)==len(replay.data)==20,'layers')
    for name,a,b in zip(message.layers,message.data,replay.data):
        require(a.layout==b.layout and np.array_equal(a.data,b.data,equal_nan=True),name)
    return len(replay.layers)


def read_frame(name, row, ns, base, engine):
    n = row['frame']
    with np.load(OUT/name/f'frame_{n:04}.npz',allow_pickle=False) as data:
        p = {k:data[k] for k in data.files}
    # SciPy on the GPU environment and in ROS can differ by one binary64
    # ULP when rotating quaternions. Translations and timestamps are exact.
    require(int(p['ns'])==ns and np.array_equal(p['base'][:,3],base[:,3])
            and np.allclose(p['base'],base,atol=1e-14,rtol=0.),'unpaired saved pose')
    i,j = (120+np.rint(p['xy'][:2]/.04).astype(int)-FOOTPRINT).T
    require(all((a>=0).all() and (a<241).all() for a in (i,j)),'goal outside observation')
    probe = row['probe']
    u,v = 120+np.rint(p['xy'][:2]/.04).astype(int)-probe['world_cell']
    require(all(bool(p[k][u,v])==probe[k] for k in ('hard','me','ob','fresh','v')),'probe mismatch')
    engine.ingest(p,p['root_m'])
    plan = engine.plan()
    summary = dict(frame=n, goal_measured=int(p['me'][i,j].sum()),
                   goal_hard_cells=FOOTPRINT[p['hard'][i,j]].tolist(),
                   goal_veto_cells=FOOTPRINT[p['ob'][i,j]].tolist(),
                   probe_h_m=probe['h'], probe_residual_m=probe['residual'],
                   probe_s2=float(p['s'][2,u,v]) if probe['v'] and probe['me'] else None,
                   plan_status=plan['status'], why=plan['why'], planned_end=plan['planned_end'],
                   remaining_m=plan['remaining_goal_m'])
    if name=='nav36_before' and n in (17,18):
        summary['matching_archived_layers'] = grid_check(ns,p)
    return summary


def main():
    info, original = logs('nav36_before',20)
    updated, revised = logs('nav36_after',20)
    require(info['weight_sha256']==updated['weight_sha256'] and
            updated['empty_cell_initialization']=='first_valid_batch','unexpected model or profile')
    file = RUN/'sample/sample_0.db3'
    capture = json.loads((RUN/'compare.json').read_text())
    require(sha256(file.read_bytes()).hexdigest()==capture['db3_sha256'],'bag hash')
    for rows in (original,revised):
        require(all(r['probe']['world_cell']==[-1,97] for r in rows),'diagnostic address')
        require([len(r['probe']['beams']) for r in rows]==[2]+[0]*19,'unexpected input beams')
        require([r['probe']['accepted'] for r in rows]==[2]+[0]*19,'unexpected fusion count')
        require(all(r['probe']['last_seen_s']==.1 for r in rows),'observation clock')
    beams=original[0]['probe']['beams']
    require(beams==revised[0]['probe']['beams'],'different first beams')
    config=json.loads(Path('src/scout_perception/scout_perception/mapper.json').read_text())['config']
    variance=config['initial_variance']
    expected=float(np.mean([b['xyz'][2]*variance/(variance+b['noise_variance']) for b in beams]))
    direct=float(np.mean([b['xyz'][2] for b in beams]))
    require(abs(original[0]['probe']['h']-expected)<1e-6 and
            abs(revised[0]['probe']['h']-direct)<1e-6,'first observation bias not explained')
    arms = [('nav36_before',original),('nav36_after',revised)]
    engines = {k:Engine(','.join(map(str,GOAL)),sim_prior=True) for k,_ in arms}
    summaries = {k:[] for k,_ in arms}
    for n,(ns,batch) in enumerate(samples(file),1):
        position=batch['odom'].pose.pose
        base=matrix(position.orientation,position.position)
        digest=sha256(batch['points'].data).hexdigest()
        for k,rows in arms:
            row=rows[n-1]
            require(row['ns']==ns and row['sha256']==digest,'unpaired raw cloud')
            summaries[k].append(read_frame(k,row,ns,base,engines[k]))
    require(all(len(x)==20 for x in summaries.values()),'incomplete archive')
    require(summaries['nav36_before'][17]['plan_status']=='goal_hard_obstacle' and
            not any(r['goal_veto_cells'] for r in summaries['nav36_after']),'regression')
    sensitivity={}
    for label in ('nav36_zminus4','nav36_zplus32'):
        meta,rows=logs(label,20)
        require(all((a['sha256'],a['ns'])==(b['sha256'],b['ns'])
                    for a,b in zip(rows,original)),'unpaired datum test')
        deltas=[r['datum_difference'] for r in rows]
        sensitivity[label]=dict(shift_z=meta['shift_z'],frames=len(rows),
            **{k:(max if k.startswith('max_') else sum)(d[k] for d in deltas) for k in deltas[0]})
    indoor_meta, indoor=logs('plane_indoor_flat02',82)
    require(indoor_meta['empty_cell_initialization']=='first_valid_batch','wrong Indoor profile')
    indoor_checks={k:sum(row[k] for row in indoor)
                   for k in ('archive_hard_measured','archive_hard_not_vetoed')}
    require(not any(indoor_checks.values()),'lost Indoor hard veto')
    return dict(scope='fixed sensor feedback and offline planner only, no executed action',
        source_sha256=capture['db3_sha256'],weight_sha256=info['weight_sha256'],
        first_beams=beams, prior_variance=variance, expected_legacy_height_m=expected,
        direct_height_m=direct, initial_bias_m=original[0]['probe']['h']-direct,
        goal_pose=GOAL, goal_footprint_cells=len(FOOTPRINT), datum_tests=sensitivity,
        indoor=dict(frames=len(indoor),**indoor_checks),**summaries)


if __name__=='__main__':
    print(json.dumps(main(),indent=2,allow_nan=False))
