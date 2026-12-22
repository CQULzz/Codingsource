"""Current-only check of sealed Indoor maps, including the two holes in recovery01."""
from argparse import ArgumentParser
from pathlib import Path
from zipfile import ZipFile
import json

import numpy as np
from scipy.ndimage import distance_transform_edt
from audit_door_strip import ROOT, CASES, TICK, require, file_hash, load, masks, runs
from audit_door_terminal import GOAL, MESH_SHA, T

FOLDERS = {'sensor01': ROOT / 'indoor_door_sensor01',
           'probe01': Path('evidence/sim/indoor_door_probe01'),
           'detour02': Path('evidence/sim/indoor_door_detour02'),
           'recovery01': ROOT / 'indoor_door_recovery01'}
LENGTH = {**CASES, 'recovery01': 1097}
LABELS = ('in_map', 'full_context', 'measured', 'valid', 'hard', 'obstacle', 'expired',
          'finite', 'pass50', 'pass65')


def check(folder):
    run = folder.name.removeprefix('indoor_door_')
    def doc(name):
        return json.loads((folder / (name + '.json')).read_text())

    release = doc('released')
    require(release['GPU_use_released'] and not release['owned_simulations_running'], 'not sealed')
    source = doc('sources')
    pinned = {}
    for name in ('fusion121.py', 'gpu.py', 'mapper.json', 'upstream.py', 'messages.py'):
        path = Path('src/scout_perception/scout_perception') / name
        pinned[name] = file_hash(path)
        require(pinned[name] == source[str(path)], 'perception version mismatch')
    require({'terrain_profile:=flat', 'variance_profile:=cmu', 'scene:=indoor',
             'goal:=1.16,16.36,1.5707963267948966'} <= set(doc('cmd')), 'wrong run')
    history = doc('history')
    for name in ('rejection_cdr.zip', 'rejection_cdr.json', 'receipts.jsonl', 'trajectory.jsonl'):
        require(file_hash(folder / name) == history['sha256'][name], 'archive mismatch')
    meta = doc('rejection_cdr')
    require(meta['sha256'] == history['sha256']['rejection_cdr.zip'], 'wrong archive')
    n = LENGTH[run]
    missing = [351, 553] if run == 'recovery01' else []
    stamps = sorted(int(x) for x in meta['frames'])
    require(stamps == [i*TICK for i in range(1, n+1) if i not in missing], 'unexpected stamps')
    require(meta['count'] == history['continuous_pairs'] == (350 if missing else n)
            and history['all_reports_replayable'] == (not missing), 'incorrect prefix')
    if missing:
        require(history['missing_observation_for_report_ns'] == [i*TICK for i in missing],
                'unexpected missing reports')
        require(file_hash(folder.parent / (folder.name+'.runner/feedback/gazebo_mesh.f64')) == MESH_SHA,
                'wrong recovery mesh')
    trajectory = list(map(json.loads, (folder / 'trajectory.jsonl').read_text().splitlines()))
    statuses = [json.loads(x)['result'] for x in (folder / 'receipts.jsonl').read_text().splitlines()]
    require(len(trajectory) == n+1 and len(statuses) == n, 'ack count')
    # Verify the integer roll in move_to(). This uses only odometry, even at missing HT times.
    poses = np.array([row['odom_xyyaw'][:2] for row in trajectory[:n]])
    anchors = np.floor(poses/.04+.5).astype(int)
    prev = np.vstack((np.zeros((1, 2)), anchors[:-1]))
    pixel = (anchors*.04 - (prev*.04).astype(np.float32))/.04
    require(np.array_equal(np.rint(pixel).astype(int), anchors-prev), 'integer roll mismatch')
    readers = np.array(T.OFF)+GOAL
    flags = np.zeros((n, 8, len(LABELS)), bool)
    scores = np.full((n, 8), np.nan)
    windows = []
    no_source = 0
    void_valid = 0
    with ZipFile(folder / 'rejection_cdr.zip') as z:
        require(len(z.namelist()) == 2*len(stamps), 'extra ZIP records')
        for ns in stamps:
            v = ns//TICK
            a = v-1
            p, origin, pose = load(z, meta, v)
            require(trajectory[a]['stamp_ns'] == statuses[a]['stamp_ns'] == ns and
                    statuses[a]['version'] == v and trajectory[v]['source_status'] == statuses[a] and
                    np.allclose(trajectory[a]['odom_xyyaw'], pose, rtol=0, atol=1.e-8), 'pose or ack')
            require(np.max(np.abs(np.asarray(p['xy'])-np.r_[anchors[a]*.04, .04])) < 1.e-8 and
                    np.array_equal(origin-120, anchors[a]), 'grid centre')
            source_mask, _ = masks(p)
            # All world cells in this rectangle are separated from all mesh triangles in XY.
            x = origin[0]-np.arange(241)
            y = origin[1]-np.arange(241)
            box = np.ix_((x >= -24) & (x <= 74), (y >= 429) & (y <= 461))
            void = p['h'][box]
            no_source += void.size
            require(not np.isfinite(void).any() and not p['hard'][box].any() and
                    not source_mask[box].any(), 'unexpected source in empty volume')
            check_area = p['v'][np.ix_((x >= 7) & (x <= 43), (y >= 415) & (y <= 428))]
            void_valid += check_area.size
            require(not check_area.any(), 'eligible reader inside exclusion belt')
            i, j = (origin-readers).T
            seen = (i >= 0) & (i <= 240) & (j >= 0) & (j <= 240)
            full = (i >= 31) & (i <= 209) & (j >= 31) & (j <= 209)
            idx = i.clip(0, 240), j.clip(0, 240)
            s = p['s'][np.arange(8), idx[0], idx[1]]
            scores[a, seen] = s[seen]
            flags[a] = np.stack([seen, full, *(seen & p[k][idx] for k in ('me','v','hard','ob','expired')),
                                 seen & np.isfinite(s), seen & (s >= .5), seen & (s >= .65)], axis=-1)
            if full[2]:
                w = np.s_[i[2]-25:i[2]+26, j[2]-25:j[2]+26]
                near = distance_transform_edt(~source_mask)*.04 <= .25
                far = int((~near[w]).sum())
                exp = int(p['expired'][w].sum())
                require(far >= 612 and not p['v'][i[2], j[2]], 'terminal lower bound')
                windows.append([v, far, exp])
    detail = []
    for k, xy in enumerate(readers):
        finite = scores[np.isfinite(scores[:,k]), k]
        detail.append(dict(k=k, xy=xy.tolist(), counts=dict(zip(LABELS,flags[:,k].sum(0).tolist())),
                           ranges={label:runs(flags[:,k,b],1) for b,label in enumerate(LABELS)},
                           min_max=[float(finite.min()),float(finite.max())] if len(finite) else None))
    return dict(run=run, paired=len(stamps), missing_ht=missing, reports=n, unpaired_end=n+1,
                current_only=True, archive_sha256=meta['sha256'], perception_sha256=pinned,
                max_roll_residual_cells=float(np.max(np.abs(pixel-np.rint(pixel)))),
                void_height_checks=no_source, exclusion_v_checks=void_valid, readers=detail,
                original_full_windows_v_far_expired=windows)


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('run', choices=FOLDERS)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = check(FOLDERS[args.run])
    with args.output.open('x') as out:
        json.dump(result, out, allow_nan=False, separators=(',', ':'))
    print(args.run, result['paired'], result['readers'][2], file_hash(args.output))
