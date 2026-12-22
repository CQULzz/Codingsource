"""Offline evidence binding. Arrival, passage geometry and motion approval stay separate."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys
from history import TICK,canonical
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from prior_audit import inspect

parser=ArgumentParser()
parser.add_argument('folder',type=Path)
folder=parser.parse_args().folder
read=lambda f:json.loads((folder/f).read_text())
rows=lambda f:list(map(json.loads,(folder/f).open()))
h=read('history.json')
p=read('passage.json')
s=read('sweep.json')
integrity=read('integrity.json')
a=inspect(folder)
records=rows('trajectory.jsonl')
steps=rows('step_sha.jsonl')
nav={r['result']['stamp_ns']:r['result'] for r in rows('audit.jsonl') if r['topic']=='navigation_status'}
if (folder/'receipts.jsonl').is_file():
    for row in rows('receipts.jsonl'):
        r=row['result']
        nav[r['stamp_ns']]=r
assert len(records)==len(steps)==p['poses']==h['entities']
assert h['sha256']['trajectory.jsonl']==s['trajectory_sha256']==p['trajectory_sha256']==a['trajectory_sha256']
assert h['sha256']['audit.jsonl']==p['audit_sha256']==a['audit_sha256']
assert h['reports']==len(nav) and integrity['pairs']==h.get('continuous_pairs',h['paired_frames'])
rejected_motion=[]
miss=[]
for tr,row in zip(records,steps):
    t=tr['stamp_ns']
    pose={k:tr[k] for k in ('stamp_ns','x','y','z','yaw')}
    action={k:tr[k] for k in ('signed_m','turn_rad','source_plan_ns','nav_ack_ns','source_version')}
    r=nav.get(t-TICK)
    if r:
        action.update({k:r.get(k) for k in ('stamp_ns','version','ok','word','ingress','terminal_word')})
    assert t==row['stamp_ns'] and tr['cloud_sha256']==row['cloud_sha256']
    assert sha256(canonical(pose)).hexdigest()==row['pose_sha256']
    assert sha256(canonical(action)).hexdigest()==row['action_sha256'] and action==row['action']
    if tr['signed_m'] or tr['turn_rad']:
        if not r or not r.get('ok') or not r['word'] or ('source_status' in tr and tr['source_status']!=r):
            rejected_motion.append(t)
        if t not in nav:
            miss.append(t)
join=a['joins']
trace_ok=(not p['trajectory_issues'] and not join['invalid'] and not join['duplicate_status_ns'] and
          not join['extra_status_ns'] and not join['trajectory_gaps_ns'] and not miss)
approved=not (rejected_motion or h['motion_without_matching_approval_ns'])
same_scene=p['scene_sweep']['bound_to_run'] and p['scene_sweep']['indoor_mesh_matches']
mesh_ok=same_scene and s['ok'] and p['scene_sweep']['continuous_body_clear'] and p['scene_sweep']['sampled_wheel_support_ok']
evidence_ok=(approved and trace_ok and not h.get('conflicting_receipt_ns') and h['all_reports_replayable'] and integrity['all_file_hashes_match'] and
             integrity['every_raw_message_sha256_and_stamp_checked'])
cross={}
for key,part in p['passage'].items():
    proof=part['verified_passage']
    raw=part['passed']
    counts=proof['support'] if proof else None
    direction=None
    if proof:
        legs=[q for q in records if proof['entry_ns']<=q['stamp_ns']<=proof['fully_clear_ns']]
        direction=dict(forward_m=sum(max(0,q['signed_m']) for q in legs),
                       reverse_m=sum(max(0,-q['signed_m']) for q in legs),absolute_yaw_rad=sum(abs(q['turn_rad']) for q in legs))
    cross[key]=dict(entered=part['entered'],geometric_passage=raw,body_motion_in_gate=direction,
                    verified_passage=bool(raw and mesh_ok and evidence_ok and counts['fully_measured_throughout'])
                    if raw is not None else None)
stopped=records[-1]['signed_m']==records[-1]['turn_rad']==0.
print(json.dumps(dict(run=folder.name,
    frames=len(records),reports=len(nav),reports_by_status=Counter(r['status'] for r in nav.values()),
    archive_verified=integrity['all_file_hashes_match'],every_action_and_pose_digest_checked=True,
    moving_frames=sum(bool(q['signed_m'] or q['turn_rad']) for q in records),
    moving_without_saved_permit=rejected_motion,moving_without_new_report=miss,authorized_motion=approved,
    missing_status=join['missing_status_ns'],terminal_readback_stationary=stopped,
    continuous_sweep_and_wheel_probes=mesh_ok,executed_support=a['frames_with_nonzero_executed_cells'],
    outside_and_fully_measured=a['fully_outside_and_all_measured_frames'],
    first_outside_and_fully_measured=a['first_fully_outside_and_all_measured'],
    arrival=p['arrival'],gate=cross,run_evidence_complete_for_motion=evidence_ok,
    scope='Passage is from lower to higher y with either driving gear. A separate arrival does not establish passage. '
          'No simulated wheel dynamics. Final unacknowledged stationary rows do not count as terrain observations.'),
    indent=2,allow_nan=False))
