#!/usr/bin/env python3
"""Read the retained full GridMap CDRs at the historical decision boundary.

No ROS participant, GPU, route search or assumed score. Each retained raw
message is bound to the independent narrow strip and the simultaneous status.
"""
import argparse
import gzip
import hashlib
import json
from pathlib import Path

from grid_map_msgs.msg import GridMap
import numpy as np
from rclpy.serialization import deserialize_message
from scout_navigation.messages import decode_grid

from audit_navigation import require
from lane import encode, RECORD


def visible_context(a, centre, sign):
    """Locate a lost validity bit without reconstructing the hidden context."""
    columns = []
    # Work in cells counted forward from this trial's own origin. A published
    # 241-wide crop excludes 25 rows on each side of the 291-wide context.
    edge = sign*centre[1]+120
    mid = centre[0]+120
    if not 25<=mid<=215 or not edge-240<=230<=262<=edge:
        return None
    def view(name, low, high):
        ids = [centre[1]+120-sign*j for j in range(low,high+1)]
        return a[name][mid-25:mid+26,ids]
    for j in range(255,263):
        k = centre[1]+120-sign*j
        columns.append(dict(local_j=sign*j,middle_51_valid=int(a['v'][mid-25:mid+26,k].sum()),
                            all_241_valid=int(a['v'][:,k].sum()),centre_valid=bool(a['v'][mid,k])))
    # This is a necessary-condition check on published cells only. When the
    # preceding centre has v=1 and the next has v=0, the single new column
    # is the only place a new veto can be added. Gaps in near-neighbour
    # support can also trigger v=0 and are not published independently.
    direct = view('me',230,edge)
    clean = bool(direct.all() and not view('ob',230,edge).any() and not view('hard',230,edge).any())
    first = next((j for j in range(231,edge+1)
                  if not a['v'][mid,centre[1]+120-sign*j] and a['v'][mid,centre[1]+120-sign*(j-1)]),None)
    transition = None
    if first is not None and first>=255 and clean and first+25>=edge+7:
        transition = dict(first_invalid_local_j=sign*first,
                          if_new_veto_it_is_in_local_j=sign*(first+25),
                          if_coverage_failed_missing_neighbours_count_range=[261,311],
                          if_coverage_failed_possible_missing_local_j=[sign*(edge+7),sign*(first+25)])
    return dict(visible_forward_edge_local_j=sign*edge,columns=columns,
                evaluated_local_j=[sign*230,sign*edge],visible_cells=int(direct.size),
                all_visible_cells_direct_without_veto=clean,conditional_boundary=transition,
                caveat='Conditional on the pinned CUDA support rule. The full input is not published. '
                       'A missing context neighbour and a veto cannot be distinguished here.')


def review(root):
    raw = (root/'navigation.jsonl').read_bytes()
    events = [json.loads(s) for s in raw.splitlines(keepends=True) if s.endswith(b'\n')]
    strip = (root/'lane.bin').read_bytes()
    messages = {k:{} for k in ('ht','navigation_status','path')}
    for item in events:
        key = item['topic']
        if key not in messages:
            continue
        payload = item.get('result',item)
        t = payload['stamp_ns']
        if t not in (14400000000,14500000000,14600000000):
            continue
        require(t not in messages[key], 'duplicate event')
        messages[key][t] = payload
    frames = []
    for v in (144,145,146):
        t = v*100000000
        ht,status,path = [messages[k][t] for k in ('ht','navigation_status','path')]
        packed = (root/f'ht_{t}.cdr.gz').read_bytes()
        blob = gzip.decompress(packed)
        digest = hashlib.sha256(blob).hexdigest()
        require(digest==ht['ht_sha256'] and status['map_ns']==status['plan_ns']==t and
                status['version']==v and status['path_poses']==path['poses'], 'unmatched receipt')
        msg = deserialize_message(blob,GridMap)
        packet = decode_grid(msg)
        centre = tuple(round(k/.04) for k in packet['xy'][:2])
        require(msg.header.frame_id=='map' and packet['ns']==t and len(msg.layers)==20 and
                list(msg.layers)==ht['layers'] and list(packet['xy'][:2])==ht['center'][:2] and
                abs(packet['xy'][2]-.04)<1.e-8,'invalid GridMap')
        a = {k:np.asarray(item.data).reshape(241,241).T for k,item in zip(msg.layers,msg.data,strict=True)}
        valid = packet['v'] & packet['ph'] & ~packet['ob']
        scores = packet['s']
        require(np.all(np.isfinite(scores)==valid[None]) and np.all(np.isnan(scores[:,~valid])) and
                np.all((scores[:,valid]>=0.) & (scores[:,valid]<=1.)) and
                valid.sum()==ht['all_eight_valid'], 'direction transport inconsistent')
        narrow = encode(t,digest,a,centre)
        require(narrow==strip[(v-1)*RECORD.itemsize:v*RECORD.itemsize] and
                hashlib.sha256(narrow).hexdigest()==ht['lane_sha256'], 'unaligned or changed strip')
        sign = 1 if status['requested_goal'][1]>0 else -1
        cells = []
        for j in range(256,263):
            x,y = centre[0]+120,centre[1]+120-sign*j
            cell = dict(local_ij=[0,sign*j],in_grid=0<=x<=240 and 0<=y<=240)
            if cell['in_grid']:
                raw_scores = scores[:,x,y]
                cell.update(grid_indices=[x,y],crop_margin_cells=min(x,240-x,y,240-y),
                            **{key:bool(a[key][x,y]) for key in
                               ('me','ph','v','ob','fresh','hard','plane_valid','expired')},
                            **{key:float(a[key][x,y]) if np.isfinite(a[key][x,y]) else None
                               for key in ('h','slope_x','slope_y','residual')},
                            s0_to_s7=[float(z) if np.isfinite(z) else None for z in raw_scores])
            cells.append(cell)
        frames.append(dict(version=v,stamp_ns=t,source=status.get('prefix_source'),status=status['status'],
                           ok=status['ok'],centre=centre,grid_cdr_sha256=digest,
                           archive_sha256=hashlib.sha256(packed).hexdigest(),strip_sha256=ht['lane_sha256'],
                           number_of_layers=len(a),valid_all_channels=int(valid.sum()),tracked_readers=cells,
                           context=visible_context(a,centre,sign)))
    return dict(run=root.name,frames=frames,scope='Actual compressed CDRs and published support masks. '
                'Grid transport does not include the full 291 by 291 HT input context or search internals.')


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run',type=Path)
    print(json.dumps(review(cli.parse_args().run),indent=2,allow_nan=False))
