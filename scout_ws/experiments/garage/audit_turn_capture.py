#!/usr/bin/env python3
"""Post-run only. Keep the monitor gap and process failure separate from the raw CDR verdict.

The frozen validators operate on an in-memory projection of the *entire* HT
CDR stream. No monitor data are overwritten or interpolated. No callbacks,
DDS initialization, simulation or original release marker are produced.
"""
from collections import Counter, defaultdict
from datetime import datetime, timezone
from hashlib import sha256
from pathlib import Path
import argparse
import fcntl
import gzip
import json
import math
import statistics

import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from grid_map_msgs.msg import GridMap
from scout_bringup.audit import event
import audit_navigation
import audit_turn
import audit_turn_scores
import audit_turn_surface
import capture_turn
from check_protocol import require, digest, HERE, EVIDENCE
from study_release import participants, exclusive_json

P = EVIDENCE/'turn_protocol_01'
R = EVIDENCE/'turn32x24_01'
C = Path('/mnt/data/scout_research_20261219/garage')/R.name
STEP = 100000000
def read(path):
    return json.loads(path.read_bytes())


def process_check():
    plan, case, meta = map(read, (P/'manifest.json',P/'launch.json',R/'run.json'))
    require(plan['run']==R.name and C==Path(plan['capture']) and meta['mode']=='navigation'
            and meta['domain_id']==79 and meta['localhost_only'] and meta['arguments']==case['arguments']
            and meta['code_sha256']==case['runtime_sha256'] and meta['assets_sha256']==case['assets_sha256'],
            'unexpected runtime, arguments or assets')
    for k,h in plan['auxiliary_sha256'].items():
        require(digest(HERE/k)==h,'original validator changed '+k)
    for k,h in plan['control_sha256'].items():
        require(digest(P/k)==h,'changed protocol '+k)
    raw=(P/'console.log').read_text()
    pids=participants(raw)
    finish=(R/'finish.log').read_text().strip()
    stamp=json.loads(finish.removeprefix('GARAGE_DONE '))
    require(raw.count(finish)==1 and stamp['frames']*STEP==stamp['nav_ack_ns']==stamp['stamp_ns']
            and not stamp['hold'] and stamp['frames']<=320,'missing final acknowledgement')
    require('ValueError: inconsistent frame, source, topics or point count at 3700000000' in raw
            and not (P/'released.json').exists(),'original failure absent')
    ready=read(C/'ready.json')
    require(ready['domain']==79 and ready['localhost_only']
            and ready['script_sha256']==plan['auxiliary_sha256']['capture_turn.py'],'wrong CDR observer')
    gone={k:not Path('/proc',str(v)).exists() for k,v in {**pids,'capture':ready['pid']}.items()}
    require(all(gone.values()), 'original PID still present or reused')
    with (HERE/'.build/session.lock').open() as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    return dict(checked_utc=datetime.now(timezone.utc).isoformat(),pid_absent=gone,
        started_finished_cleanly=pids,observer_pid=ready['pid'],observer_exit_code=None,
        observer_summary=read(C/'summary.json'),lock_available=True,finish=stamp,
        harness_success=False,original_release_present=False,original_monitor_audit_accepted=False,
        monitor_failure='missing v37 HT in navigation.jsonl, collect_timing refused the run',
        sha256={str(k):digest(k) for k in (P/'console.log',P/'observer.log',P/'manifest.json',
            R/'navigation.jsonl',R/'trajectory.jsonl',R/'finish.log',R/'run.json',C/'records.jsonl',
            C/'ready.json',C/'summary.json',Path(__file__))},
        scope='Post-run PID and lock observation only. Original launcher failed in offline timing. '
              'No replacement for the missing standard release receipt or the observer exit code.')


class Blob:
    def __init__(self, value):
        self.raw = value
    def read_bytes(self):
        return self.raw
    def is_file(self):
        return True


class CdrView:
    """Use raw non-HT monitor rows and all 95 independently captured maps, marked by source."""
    name=R.name
    def __init__(self, rows):
        self.data={'navigation.jsonl':Blob(b''.join(json.dumps(row,allow_nan=False,
                  separators=(',',':')).encode()+b'\n' for row in rows))}
    def __truediv__(self,k):
        return self.data.get(k,R/k)


def make_view():
    original=[json.loads(s) for s in (R/'navigation.jsonl').read_bytes().splitlines()]
    keep=[e for e in original if e['topic']!='ht']
    watch=defaultdict(dict)
    for row in original:
        kind=row['topic']
        if kind in ('ht','points','navigation_status'):
            t=row.get('result',row)['stamp_ns']
            require(kind not in watch[t],'duplicate monitor row')
            watch[t][kind]=row
    journal=[json.loads(s) for s in (C/'records.jsonl').read_bytes().splitlines()]
    hts=[s for s in journal if s['topic']=='ht']
    require([r['version'] for r in hts]==list(range(1,96)) and len(watch)==95,'raw time coverage')
    observed=set()
    gaps, inversions, union_changes, history = [],[],[],[]
    for record in hts:
        v=record['version']
        t=v*STEP
        packed=(C/record['file']).read_bytes()
        raw=gzip.decompress(packed)
        require(sha256(raw).hexdigest()==record['cdr_sha256'] and
                sha256(packed).hexdigest()==record['gzip_sha256'],'changed CDR bytes')
        grid=deserialize_message(raw,GridMap)
        e=event(grid)
        require(e['stamp_ns']==record['stamp_ns']==t and e['frame']=='map'
                and len(e['layers'])==20 and e['resolution']==.04,'bad recorded grid')
        e.update(topic='ht',source='independent_CDR',ht_sha256=sha256(serialize_message(grid)).hexdigest())
        a={k:np.asarray(d.data).reshape(241,241).T for k,d in zip(grid.layers,grid.data,strict=True)}
        mask=a['me']>.5
        ii,jj=np.where(mask)
        cx,cy=(round(q/.04) for q in e['center'][:2])
        observed.update(zip((cx+120-ii).tolist(),(cy+120-jj).tolist()))
        e['measured_union']=len(observed)
        if len(ii):
            gx,gy=a['slope_x'][mask],a['slope_y'][mask]
            e['slope_median']=[float(np.median(gx)),float(np.median(gy))]
            e['slope_deg_median']=float(np.median(np.degrees(np.arctan(np.hypot(gx,gy)))))
        keep.append(e)
        main=watch[t].get('ht')
        pts,nav=watch[t]['points'],watch[t]['navigation_status']
        times=[pts['received_ns'],main['received_ns'] if main else None,nav['received_ns']]
        if main:
            require(all(e[k]==main[k] for k in e if k not in ('source','measured_union')),
                    f'v{v} independently captured grid differs')
            if main['measured_union']!=len(observed):
                union_changes.append(v)
            if not times[0]<times[1]<times[2]:
                inversions.append(dict(v=v,monitor_ns=times))
        else:
            gaps.append(v)
        history.append(dict(v=v,monitor_ns=times,monitor_points=pts['points'],
            monitor_ht_sha256=main['ht_sha256'] if main else None,
            monitor_union=main['measured_union'] if main else None,
            cdr_canonical_sha256=e['ht_sha256'],cdr_raw_sha256=record['cdr_sha256'],
            cdr_union=len(observed),navigation_union=nav['result']['measured_cells'],
            navigation_version=nav['result']['version'],me=e['me'],scored=e['all_eight_valid'],
            hard=e['hard'],cdr_maps_equal_to_monitor=(True if main else None)))
    require(gaps==[37],'unexpected missing HT records')
    return CdrView(keep),dict(missing_monitor_ht=gaps,cross_topic_inversions=inversions,
            monitor_union_different=union_changes,matched_ht_serializations=len(hts)-len(gaps),
            monitor_times_order=['points','ht','navigation_status'],frames=history,
            scope='All HT descriptors and cumulative direct areas recomputed using CDR only. '
                  'The v37 monitor receipt time and digest are unavailable. The independent CDR '
                  'proves publication, not the byte sequence consumed inside the planner.')


def timing(channels):
    entries=[]
    for line in (P/'console.log').read_text().splitlines():
        if '[scout_perception]: {' not in line:
            continue
        row=json.loads(line.split('[scout_perception]: ',1)[1])
        if 'device' in row:
            require(row['terrain_profile']=='local_plane' and row['variance_profile']=='cmu'
                    and row['weight_sha256']=='0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4',
                    'unexpected perception profile')
            profile=row
        elif 'ns' in row:
            v=len(entries)+1
            observation=channels['frames'][v-1]
            require(row['ns']==v*STEP and row['frame']==v and row['source']=='sim'
                    and row['points']==observation['monitor_points']
                    and row['measured']==observation['me'] and row['scored']==observation['scored']
                    and row['hard']==observation['hard']
                    and all(math.isfinite(row[k]) and row[k]>=0 for k in ('map_ms','ht_ms')),
                    f'GPU log mismatch at v{v}')
            entries.append([v,row['map_ms'],row['ht_ms']])
    require(len(entries)==95,'incomplete GPU log')
    return dict(profile=profile,map_median_ms=statistics.median(x[1] for x in entries),
        ht_median_ms=statistics.median(x[2] for x in entries),subscriber_valid=False,
        pipeline_ms=None,process_publish_ms=None,points_to_navigation_status_ms=None,
        fields=['v','map_cuda_ms','ht_cuda_ms'],events=entries,
        scope='Perception CUDA event timings only. All wall-time estimates withheld, no imputation.')


def main(folder):
    view,channels=make_view()
    gpu=timing(channels)
    verify=capture_turn.verify(view,C)
    nav=audit_navigation.audit(view)
    view.data['result.json']=Blob(json.dumps(nav,allow_nan=False,sort_keys=True).encode())
    turn=audit_turn.audit(view,True)
    surface=audit_turn_surface.measure(view)
    scores=audit_turn_scores.inspect(view,C)
    require(turn['thresholds']==read(P/'manifest.json')['motion_evaluation_thresholds'],'criterion drift')
    details=dict(cdr_verification=verify,navigation=nav,motion=turn,native=surface,raw_scores=scores,
                 independent_channels=channels,gpu=gpu)
    # Every derived result identifies the raw sources and the virtual view separately.
    provenance=dict(raw_monitor_sha256=digest(R/'navigation.jsonl'),
            raw_ledger_sha256=digest(C/'records.jsonl'),projection_sha256=sha256(
                (view/'navigation.jsonl').read_bytes()).hexdigest(),
            projection='In-memory CDR-derived HT on every frame. Other topics are original monitor '
                       'records, checked against all available CDR. Any navigation.jsonl digest inside '
                       'a validator result denotes this projection. No original timestamp is substituted. '
                       'Score transport.main_ht_sha256 denotes canonical CDR, independently corroborated '
                       'on 94 frames. There is no comparison hash from the first observer at v37.')
    for name, result in details.items():
        exclusive_json(folder/(name+'.json'),dict(provenance=provenance,result=result))
    print(json.dumps({k:{a:b for a,b in value.items() if a not in ('steps','frames','detail',
                 'paths','events','profile','raw_sha256','hashes','input_sha256','module_sha256')}
                 for k,value in details.items()},indent=2,allow_nan=False))


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder',type=Path)
    cli.add_argument('--process-only',action='store_true')
    args=cli.parse_args()
    if args.process_only:
        exclusive_json(args.folder/'process_check.json',process_check())
    else:
        main(args.folder)
