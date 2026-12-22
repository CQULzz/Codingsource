#!/usr/bin/env python3
"""Compare a closed reference refusal and a new closed run of the same 10 m task.

No ROS, simulation or learned model is run here. The tracked readers are chosen
from the original recorded refusal only after both runs have finished.
"""
import argparse
from collections import Counter
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path

from audit_direction import load, clearance, corners, swept_margin, support
from audit_navigation import require
from lane import decode, MASKS, RECORD


def records(root):
    result, poses, stamps, rows, status, hashes = load(root)
    events = [json.loads(s) for s in (root/'navigation.jsonl').read_bytes().splitlines()]
    meta = json.loads((root/'run.json').read_bytes())
    profile = meta['arguments'].get('prefix_profile','progress')
    require(meta['mode']=='navigation' and meta['domain_id']==79 and meta['localhost_only'] and
            meta['arguments']['direction_audit']=='true' and all(
                s['prefix_profile']==profile and s['search_profile']=='baseline' and
                s.get('update_profile','full')=='full' for s in status), 'settings differ from receipts')
    ht = [e for e in events if e['topic']=='ht']
    paths = {e['stamp_ns']:e for e in events if e['topic']=='path'}
    raw = (root/'lane.bin').read_bytes()
    require(len(raw)==len(stamps)*RECORD.itemsize and [e['stamp_ns'] for e in ht]==stamps,
            'unpaired strips')
    hashes.update({'lane.bin':sha256(raw).hexdigest(),'run.json':sha256((root/'run.json').read_bytes()).hexdigest()})
    packets = [decode(raw[i*RECORD.itemsize:(i+1)*RECORD.itemsize],e) for i,e in enumerate(ht)]
    retained = []
    for i,event in enumerate(ht,1):
        path = root/f"ht_{event['stamp_ns']}.cdr.gz"
        if path.is_file():
            content = path.read_bytes()
            require(sha256(gzip.decompress(content)).hexdigest()==event['ht_sha256'], 'changed HT archive')
            retained.append(i)
            hashes[path.name] = sha256(content).hexdigest()
        elif 'prefix_profile' in meta['arguments'] and i in (144,145,146):
            raise ValueError(f'missing archived HT v{i}')
    return dict(name=root.name, result=result, poses=poses, stamps=stamps, rows=rows, status=status,
                profile=profile, ht=ht, paths=paths, packets=packets, hashes=hashes, meta=meta,
                retained=retained)


def common(a, b, fields, until):
    n = min(len(a),len(b))
    differences = {}
    for i in range(n):
        diff = [k for k in fields if a[i].get(k)!=b[i].get(k)]
        if diff:
            differences[i+1] = diff
    first = next(iter(differences),None)
    return dict(identical_initial_frames=n if first is None else first-1,
                first_difference_v=first,fields=differences.get(first,[]),unequal_extent=len(a)!=len(b),
                compared_through_reference=min(n,until),
                differences_through_reference={i:d for i,d in differences.items() if i<=until})


def action(q):
    return ('forward' if q['signed_m']>0 else 'reverse' if q['signed_m']<0 else
            'pivot' if q['turn_rad'] else 'hold')


def reader(packet, channel, y):
    k = y-int(packet['centre_ij'][1])+120
    if not packet['in_view'] or not 0<=k<=240:
        return None
    mask = {key:bool(packet['flags'][9,k] & (1<<i)) for i,key in enumerate(MASKS)}
    score = float(packet[channel][k])
    valid = mask['ph'] and mask['v'] and not mask['ob']
    require(valid==math.isfinite(score) and (not valid or 0<=score<=1), 'invalid reader mask')
    return dict(**mask,score=score if valid else None)


def inspect(data, reference, details):
    rows, states, poses = data['rows'], data['status'], data['poses']
    sign = 1 if data['result']['target'][1]>0 else -1
    channel = 's2' if sign==1 else 's6'
    origin = 0 if sign==1 else 1
    old = reference['straight_centreline']
    require(old['available'] and old['travel_channel']==channel and old['goal_j']==sign*250 and
            math.dist(data['result']['target'],[0.,sign*10.,sign*math.pi/2])<1.e-7 and
            math.dist(poses[0,:2],(40.,39.+10*origin))<1.e-7, 'wrong fixture')
    v0 = reference['frame']
    cells = [item['local_j'] for item in old['missing']]
    require(cells and len(set(cells))==len(cells), 'no distinct missing readers')
    selected, carried, executed, actions = Counter(),Counter(),Counter(),Counter()
    first_score, first_low, first_use, unavailable_uses = {},{},{},[]
    progression, selections, trace, transitions = [],[],[],[]
    renewed = first_full = first_confirmed = past_stop = first_clear = first_sweep_clear = None
    by_version = {}
    for i, (q,s,packet) in enumerate(zip(rows,states,data['packets'],strict=True)):
        v = i+1
        stamp = q['stamp_ns']
        require(stamp==s['stamp_ns']==int(packet['stamp_ns']), 'misaligned authorization')
        gates = {y:reader(packet, channel, y) for y in cells}
        for y,item in gates.items():
            if item and item['score'] is not None:
                first_score.setdefault(y,dict(v=v,score=item['score'],me=item['me'],fresh=item['fresh']))
                if item['score']<.50:
                    first_low.setdefault(y,v)
        signature = tuple('-' if g is None else '?' if g['score'] is None else
                          'L' if g['score']<.5 else 'D' if g['me'] else 'I' for g in gates.values())
        if not progression or progression[-1]['state']!=''.join(signature):
            progression.append(dict(v=v,state=''.join(signature)))
        if v>=v0 and renewed is None and all(c=='D' for c in signature) and not first_low:
            renewed = v
        if past_stop is None and sign*q['map_y'] > sign*reference['measured_pose'][1]+1.e-6:
            past_stop = v
        margin = clearance(corners(poses[i]))[origin]
        if first_clear is None and margin>0:
            first_clear = v
        nxt = None
        source = s.get('prefix_source')
        choice = s['status']=='verified_prefix' and s['ok'] and not s['revalidated']
        final_route = bool(s['ok'] and not s['intermediate'] and not s['at_final_goal'] and
                           s['planned_end'] and math.dist(s['planned_end'],s['requested_goal'])<1.e-6)
        if v>=v0 and first_full is None and final_route:
            first_full = v
        if i+1 < len(states):
            r, after = rows[i+1], states[i+1]
            kind = action(r)
            actions[kind] += 1
            require(r['source_version']==v and r['nav_ack_ns']==stamp and
                    (kind=='hold' or (r['source_plan_ns']==stamp and s['ok'])), 'unbound step')
            delta = poses[i+1]-poses[i]
            delta[5] = math.remainder(delta[5],math.tau)
            gap = swept_margin(poses[i],poses[i]+delta)[origin]
            if first_sweep_clear is None and gap > 0:
                first_sweep_clear = v+1
            nxt = dict(observed_v=v+1, action=kind, signed_m=r['signed_m'], turn_rad=r['turn_rad'],
                       delta_xyz=delta[:3].tolist(), delta_yaw=float(delta[5]),
                       robot_min_swept_gap_to_own_prior_m=gap, after=support(after,'executed'),
                       path_first_xy=data['paths'][stamp].get('next_xy'))
            if kind!='hold':
                executed[source or 'final_goal'] += 1
                if final_route and v>=v0 and first_confirmed is None:
                    first_confirmed = v+1
            # Only exact, axis-aligned physical one-cell forward steps allow
            # the old centre-line readers to be attributed to this motion.
            j = round(q['map_y']/.04)
            if kind=='forward' and all(abs(a['map_x'])<1.e-6 and abs(a['map_y']-b*.04)<1.e-6
                    and abs(math.remainder(a['yaw']-sign*math.pi/2,math.tau))<1.e-6
                    for a,b in ((q,j),(r,j+sign))):
                for y in (j+sign*12,j+sign*13):
                    if y in gates:
                        item = gates[y]
                        first_use.setdefault(y,dict(authorized_v=v,observed_v=v+1,reader=item))
                        if not item or not item['me'] or item['score'] is None or item['score']<.5 or y in first_low:
                            unavailable_uses.append(dict(v=v,local_j=y))
        view = {k:s.get(k) for k in ('status','ok','stats','why','terminal_reason','prefix_source',
                'prefix_trials','intermediate','planned_end','requested_goal','word','ingress','prior_gates',
                'scored_gates','gate_margin','measured_pose','remaining_goal_m','probe_proof','detour_proof')}
        if choice:
            require(source in ('prior_boundary','measured_hub','direction_probe','observation_detour'),
                    'unrecognized prefix source')
            selected[source]+=1
            if source=='observation_detour':
                proof = s.get('detour_proof')
                require(proof and proof['version']==v and proof['root']==s['grid_root'] and
                        proof['return_end'][:3]==proof['extension_return_end'][:3]==proof['root'][:3] and
                        proof['return_word'] and proof['extension'], 'missing or mismatched detour proof')
            if source=='direction_probe':
                proof = s.get('probe_proof')
                require(proof and proof['version']==v and proof['root']==s['grid_root'] and
                        proof['return_end'][:3]==proof['root'][:3] and
                        math.dist(proof['return_pose'][:2],s['measured_pose'][:2])<1.e-7 and
                        abs(math.remainder(proof['return_pose'][2]-s['measured_pose'][2],math.tau))<1.e-7 and
                        math.dist(proof['measured_start'][:3],s['measured_pose'][:3])<1.e-7 and
                        proof['missing_reader'] and proof['return_word'], 'missing or mismatched probe proof')
            reader_match = None
            if source=='direction_probe':
                reader_match = tuple(proof['missing_reader']) in {(0,y,int(channel[1])) for y in cells}
            selections.append(dict(v=v,source=source,goal=s['planned_end'],next_step=nxt,
                                   missing_reader_matches_historical_set=reader_match,
                                   probe_proof=s.get('probe_proof'),detour_proof=s.get('detour_proof')))
        elif s['revalidated']:
            carried[source or 'final_goal'] += 1
        if v0-1<=v<=v0+1:
            by_version[v] = dict(**view,next_step=nxt,readers=gates,ht_sha256=data['ht'][i]['ht_sha256'],
                                 full_ht_retained=v in data['retained'],cloud_sha256=q['cloud_sha256'])
        mode = (s['status'],source,nxt['action'] if nxt else None)
        if not transitions or mode!=transitions[-1]['mode']:
            transitions.append(dict(v=v,mode=mode))
        if details and nxt:
            trace.append(dict(authorized_v=v,status=s['status'],source=source,ok=s['ok'],
                              measured_pose=s['measured_pose'],prior_gap_m=margin,**nxt))
    return dict(run=data['name'],profile=data['profile'],frames=len(states),mission=data['result']['mission_passed'],
                final_xyz=data['result']['final_map_xyz'],remaining_m=data['result']['remaining_m'],
                first_rejection=data['result']['first_rejection'],reference_window=by_version,
                same_reader_indices=cells,channel=channel,state_changes=progression,
                state_legend={'-':'outside recording','?':'no score','L':'below 0.50',
                              'D':'measured and score >= 0.50','I':'not measured and score >= 0.50'},
                first_valid_score=first_score,first_below_translation_threshold=first_low,
                all_tracked_measured_and_scored_at_or_after_reference_v=renewed,
                first_matched_forward_use=first_use,unavailable_matched_uses=unavailable_uses,
                first_position_beyond_old_stop_v=past_stop,first_final_route_at_or_after_reference_v=first_full,
                first_feedback_on_final_route_after_reference_v=first_confirmed,
                first_whole_prism_outside_start_v=first_clear,first_whole_sweep_outside_start_end_v=first_sweep_clear,
                actions=actions,new_prefix_choices=selected,revalidations=carried,
                motions_by_authorizing_source=executed,choices=selections,transitions=transitions,
                proof_backed_probe_choices_with_immediate_movement=sum(
                    x['source']=='direction_probe' and x['next_step'] is not None and
                    x['next_step']['action']!='hold' for x in selections),
                retained_ht_versions=data['retained'],hashes=data['hashes'],**({'steps':trace} if details else {}))


def compare(reference, candidate, details=False, anchor=None):
    a = records(reference)
    b = a if reference.resolve()==candidate.resolve() else records(candidate)
    anchor = anchor or reference
    base = a if anchor.resolve()==reference.resolve() else records(anchor)
    refusal_blob = (anchor/'refusal.json').read_bytes()
    original = json.loads(refusal_blob)
    sign = 1 if base['result']['target'][1]>0 else -1
    missing = original.get('straight_centreline',{}).get('missing',[])
    require(original.get('frame')==145 and original.get('original_verdict')=='edge_budget' and
            original['stamp_ns']==14500000000 and len(missing)==7 and
            {m['local_j'] for m in missing}=={sign*j for j in range(256,263)} and
            abs(original['measured_pose'][1]-sign*5.76)<1.e-6 and
            original['measured_pose']==base['status'][144]['measured_pose'],
            'expected the original 10 m v145 refusal as anchor')
    require(a['profile']=='progress' and base['profile']=='progress' and
            base['result']['first_rejection'] and base['result']['first_rejection']['version']==original['frame'] and
            original['original_verdict']==base['result']['first_rejection']['status'] and
            all(original['input_hashes'][k]==base['hashes'][k] for k in ('lane.bin','navigation.jsonl','trajectory.jsonl')),
            'unverified reference refusal')
    def options(data):
        return {k:v for k,v in data['meta']['arguments'].items() if k!='prefix_profile'}
    require(options(base)==options(a)==options(b) and
            base['meta']['assets_sha256']==a['meta']['assets_sha256']==b['meta']['assets_sha256'],
            'fixtures or assets differ')
    v = original['frame']
    fields = ('stamp_ns','points','cloud_sha256','odom_xyz','odom_xyzw')
    evidence = dict(sensor=common(a['rows'],b['rows'],fields,v),
                    control=common(a['rows'],b['rows'],('signed_m','turn_rad','source_version','nav_ack_ns','source_plan_ns'),v),
                    ht_cdr=common(a['ht'],b['ht'],('stamp_ns','ht_sha256'),v),
                    route=common(a['status'],b['status'],('status','ok','word','ingress','prefix_source','planned_end','why'),v))
    left,right = inspect(a,original,False),inspect(b,original,details)
    window = (left if base is a else inspect(base,original,False))['reference_window'][v]
    require(window['ht_sha256']==original['ht_cdr_sha256'] and window['status']==original['original_verdict']
            and all(r and r['score'] is None for r in window['readers'].values()), 'reference event changed')
    return dict(reference_v=v,diagnostic_anchor=base['name'],comparison=evidence,
                anchor_refusal_sha256=sha256(refusal_blob).hexdigest(),
                identical_inputs_through_reference=all(evidence[k]['identical_initial_frames']>=v
                                                        for k in ('sensor','control','ht_cdr')),
                same_recorded_code=a['meta']['code_sha256']==b['meta']['code_sha256'],
                same_recording=reference.resolve()==candidate.resolve(),reference=left,candidate=right,
                scope='Closed records only. The control at frame v was authorized at v-1. Reader tracking '
                      'covers the original missing centre-line gates only. Other actions and lateral '
                      'motions cannot be assigned those readers. A final route is not proof of arrival. '
                      'An accepted alternative does not identify an unreported initial search failure.')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference',type=Path)
    parser.add_argument('candidate',type=Path)
    parser.add_argument('--steps',action='store_true')
    parser.add_argument('--anchor',type=Path,help='historical progress refusal for same-version comparisons')
    args = parser.parse_args()
    print(json.dumps(compare(args.reference,args.candidate,args.steps,args.anchor),separators=(',',':'),allow_nan=False))
