#!/usr/bin/env python3
"""Report where two real closed loops diverged. No trajectory replay or control."""
import argparse
import json
from pathlib import Path

import numpy as np


def load(root, name):
    return [json.loads(line) for line in (root/name).read_text().splitlines()]


def compare(old, new):
    shots = [load(d, 'trajectory.jsonl') for d in (old,new)]
    decisions = [[v['result'] for v in load(d, 'navigation.jsonl') if v['topic']=='navigation_status']
                 for d in (old,new)]
    keys = ('stamp_ns','cloud_sha256','points','odom_xyz','odom_xyzw','signed_m','turn_rad')
    equal = 0
    for a,b in zip(*shots):
        if not all(a[k] == b[k] for k in keys):
            break
        equal += 1
    if not equal:
        raise ValueError('no common input prefix')
    reports = []
    for d, t, status in zip((old,new), shots, decisions):
        row = status[equal-1]
        if row['stamp_ns'] != t[equal-1]['stamp_ns']:
            raise ValueError('misaligned trigger')
        obs = {}
        patch = d / f"cell_{row['stamp_ns']}.npz"
        if patch.exists():
            with np.load(patch) as f:
                for k in ('h','hard','me','ob','residual','s2'):
                    val = float(f[k][8,8])
                    obs[k] = val if np.isfinite(val) else None
        reports.append(dict(run=d.name,
                            trigger={k:row.get(k) for k in ('version','stamp_ns','status','why','word','ok')},
                            cell_ij=[-1,97], trigger_cell=obs,
                            next_step={k:t[equal][k] for k in ('stamp_ns','signed_m','turn_rad','map_y')}
                            if equal < len(t) else None,
                            final_map_xyz=t[-1]['odom_xyz'], final_verdict=status[-1]['at_final_goal']))
    return dict(equal_input_prefix_frames=equal, equal_fields=keys, trials=reports,
                scope='Equality applies through the common observed prefix only. Subsequent data '
                      'are produced independently by the actual authorized motion in each run.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('old', type=Path)
    parser.add_argument('new', type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(args.old, args.new), indent=2, allow_nan=False))
