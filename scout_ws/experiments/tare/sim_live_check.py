"""Validate a *new* 391-observation TARE run. Refuse CPU playback and incomplete horizons."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from math import cos, hypot, isfinite, remainder, sin, tau
from pathlib import Path

DT = 100_000_000
N = 391
GROUP = {'way_point','local_path','global_path','runtime','runtime_breakdown','exploration_finish'}
TERRAIN = {'terrain_map','terrain_map_ext'}
BINARY = 'e67be3d644a3b09a203b17ff81647adb1bf64c096463b5158af4d6dba81ccb73'


def check(ok, message):
    if not ok:
        raise ValueError(message)


def load(path):
    return json.loads(path.read_text())


def rows(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def error(a,b):
    return hypot(a[0]-b[0],a[1]-b[1],remainder(a[2]-b[2],tau))


def exact(a,b):
    return json.dumps(a,sort_keys=True,allow_nan=False)==json.dumps(b,sort_keys=True,allow_nan=False)


def check_journal(received,plans,scene):
    """Require each actual readback and raw triple before its join, then one staged publication."""
    pending,readback,phase,n = {},None,'collect',0
    for r in received:
        check(n<len(plans),'events after final publication')
        kind,p,t = r['kind'],plans[n],(n+1)*DT
        if kind=='execution':
            e = json.loads(r['raw'])
            check(phase=='collect' and exact(r['event'],e) and e['scene']==scene
                  and e['sync_nav'] is True,'changed or misplaced controller feedback')
            expected = (n>0 and e['stamp_ns']==t and e['path_stamp_ns']==e['nav_ack_ns']==t-DT
                        and type(e.get('source_version')) is int and e['source_version']==n)
            check(r['candidate'] is expected,'wrong readback attribution')
            if expected:
                check(readback is None,'duplicate body readback')
                readback = e
        elif kind in ('points','odom','ht'):
            key = '/scout/'+kind
            check(phase=='collect' and key not in pending and r['stamp_ns']==t,'late or repeated input')
            pending[key] = r['sha256']
        elif kind=='join':
            check(phase=='collect' and r['stamp_ns']==t and len(pending)==3
                  and pending==r['cdr_sha256']==p['cdr_sha256'] and (readback is not None)==bool(n)
                  and exact(r['consumed_readback'],readback),'unbound join or missing readback')
            phase = 'publish'
        elif kind in ('staged_before_publish','issued'):
            check(r['stamp_ns']==t and type(r['version']) is int and r['version']==n+1
                  and exact(r['source_frame'],p['tare']['source_frame']),'wrong published version or target')
            if kind=='staged_before_publish':
                check(phase=='publish','missing join or duplicate publish hook')
                phase = 'issued'
            else:
                check(phase=='issued' and r['ok'] is p['navigation']['ok']
                      and r['word']==p['navigation']['word'],'wrong issue order or action')
                pending,readback,phase,n = {},None,'collect',n+1
        else:
            raise ValueError('unexpected planner event '+kind)
    check(n==len(plans),'incomplete planner journal')


def validate(out, terminal_receipt, *, before_seal=False):
    """Require the controller's own locked receipt independent of planner-side evidence."""
    out,terminal_receipt = Path(out).resolve(),Path(terminal_receipt).resolve()
    request = load(out/'request.json')
    check(request.get('source')=='live_aede' and request['domain']==77,'not a live simulation')
    manifest = load(out/'inputs.json')
    check(manifest['variant']=='upstream' and manifest['domain']==81 and manifest['scene']==request['scene']
          and manifest['binaries']['native']==BINARY,'wrong native instance')
    trajectory = Path(request['sim_evidence'])/'trajectory.jsonl'
    tr,plans = rows(trajectory),rows(out/'decisions.jsonl')
    check(len(tr)==len(plans)==N,'requires 391 measured observations and 391 replies')
    terminal = load(out/'terminal.json')
    check(terminal['index']==N and terminal['stamp_ns']==N*DT and terminal['decision_issued']
          and terminal['controller_stop_required'] and terminal['readback']['source_version']==N-1,
          'missing planner terminal observation')
    check(terminal_receipt.resolve()==trajectory.with_name('terminal.json').resolve()
          and terminal_receipt.resolve()!=(out/'terminal.json').resolve(),'need independent controller receipt')
    receipt = load(terminal_receipt)
    last_status = receipt['source_status']
    check(exact(last_status,plans[-1]['navigation']) and exact(last_status,json.loads(receipt['source_status_raw']))
          and receipt['source_status_sha256']==sha256(receipt['source_status_raw'].encode()).hexdigest()
          and receipt['frames']==receipt['source_version']==receipt['published_steps']==N
          and receipt['intervals']==N-1 and receipt['stamp_ns']==receipt['nav_ack_ns']==receipt['source_plan_ns']==N*DT
          and receipt['motion_issued'] is False and receipt['locked'] is True and receipt['session']
          and receipt['trajectory_sha256']==sha256(trajectory.read_bytes()).hexdigest()
          and receipt['path_poses']==len(plans[-1]['path'])
          and error(receipt['entity_xyyaw'],(tr[-1]['x'],tr[-1]['y'],tr[-1]['yaw']))<2.e-7
          and error(receipt['odom_xyyaw'],tr[-1]['odom_xyyaw'])<2.e-7,'terminal controller status does not match')
    outgoing = trajectory.with_name('published_feedback.jsonl')
    closed_path,seal_path = trajectory.with_name('closed.json'),trajectory.with_name('seal.json')
    check(receipt['published_feedback_sha256']==sha256(outgoing.read_bytes()).hexdigest(),'feedback changed')
    if not before_seal:
        closed,seal = load(closed_path),load(seal_path)
        check(closed['session']==seal['session']==receipt['session']
              and closed['locked'] is True and closed['published_steps']==N and closed['stamp_ns']==N*DT
              and closed['seal_sha256']==sha256(seal_path.read_bytes()).hexdigest()
              and seal['complete'] is True and seal['terminal_sha256']==sha256(terminal_receipt.read_bytes()).hexdigest()
              and seal['trajectory_sha256']==receipt['trajectory_sha256'],'unsealed or changed final evidence')
    native = rows(out/'native.jsonl')
    check(not any(e['event']=='fault' for e in native),'native fault')
    check(sum(e['event']=='startup_excluded' and e['index']==0 for e in native)==1,'startup not excluded')
    check([e['index'] for e in native if e['event']=='input']==list(range(1,N+1)),'native input horizon')
    check(all(a['index']<=b['index'] and a['elapsed_s']<=b['elapsed_s'] for a,b in zip(native,native[1:])),
          'native receipt order')
    received = rows(out/'receipts.jsonl')
    check_journal(received,plans,request['scene'])
    check([r['raw'] for r in received if r['kind']=='execution']==outgoing.read_text().splitlines(),
          'controller feedback missing or re-ordered at planner')
    joins = [r for r in received if r['kind']=='join']
    check(exact(terminal['readback'],joins[-1]['consumed_readback'])
          and terminal['cdr_sha256']==plans[-1]['cdr_sha256']
          and terminal['cloud_sha256']==tr[-1]['cloud_sha256']
          and terminal['measured_cells']==last_status['measured_cells']
          and terminal['prior_cells']==last_status['prior_cells']
          and error(terminal['measured_xyyaw'],tr[-1]['odom_xyyaw'])<2.e-7,'unbound terminal planner receipt')
    status,states = Counter(),Counter()
    resets,held,zero,refused,reverse,driven = 0,None,0,0,0.,0.
    world = {}
    for event in native:
        world.setdefault(event['index'],[]).append(event)
    for i,(plan,t) in enumerate(zip(plans,tr),1):
        source = world[i]
        count = Counter(v['event'] for v in source)
        expected = Counter(['input',*TERRAIN])
        if i%5==0:
            expected.update(GROUP)
        if count['reset_requested']:
            expected.update(['reset_requested','reset_excluded'])
        check(count==expected and source[0]['event']=='input',f'incomplete group {i}')
        by_topic = {v['event']:v for v in source}
        raw = source[0]
        check(raw['stamp_ns']==t['stamp_ns']==plan['stamp_ns']==i*DT and raw['source_ns']==(i-1)*DT
              and raw['cloud_sha256']==t['cloud_sha256']==plan['cloud_sha256'],f'wrong observation {i}')
        check(all(abs(by_topic[k]['stamp_ns']-raw['source_ns'])<=1 for k in TERRAIN),'terrain stamp')
        nav,p = plan['navigation'],plan['tare']
        check(joins[i-1]['cdr_sha256']==plan['cdr_sha256'] and exact(joins[i-1]['prior_feedback'],p['previous_feedback']),
              'planner consumed a different observation or feedback')
        check(nav['tare']==p and p['index']==nav['version']==plan['index']==i
              and nav['map_ns']==nav['stamp_ns']==nav['plan_ns']==i*DT
              and type(nav['ok']) is bool and nav['ok']==bool(plan['path'])
              and nav['path_poses']==len(plan['path']) and nav['measured_cells']>=0
              and abs(nav['measured_m2']-.0016*nav['measured_cells'])<1.e-5,'invalid planner reply')
        check(error(nav['measured_pose'],(t['x'],t['y'],t['yaw']))<2.e-7,'measured pose differs')
        if p['reset']:
            check(i>1 and p['previous_feedback']['failed'] and
                  any(v['event']=='reset_excluded' for v in world[i-1]),'missing reset acknowledgement')
            held = None
        if i%5==0:
            held = None
            if p['state']=='new':
                point = by_topic['way_point']['xyz']
                check(not by_topic['exploration_finish']['data'] and by_topic['local_path']['xyz']
                      and p['sensor_xyz']==point and p['source_frame']==i and p['valid_through']==i+4,
                      'wrong group binding')
                held = (i,p['goal'],point)
        if p['goal'] is None:
            check(not nav['ok'] and not plan['path'] and not nav['word'],'motion without native target')
        else:
            check(held==(p['source_frame'],p['goal'],p['sensor_xyz']) and
                  p['source_frame']<=i<=p['valid_through']==p['source_frame']+4 and
                  nav['requested_goal']==p['goal'],'stale or substituted proposal')
        if count['reset_requested']:
            check(source[-1]['event']=='reset_excluded' and source[-2]['event']=='reset_requested'
                  and source[-2]['feedback']['failed'] and i<N and plans[i]['tare']['reset'],
                  'unbound reset')
            resets += 1
        status[nav['status']] += 1
        states[p['state']] += 1
        if i==N:
            break
        step = tr[i]
        check(exact(step['source_status'],nav) and step['nav_ack_ns']==step['source_plan_ns']==i*DT and step['source_version']==i,
              f'controller did not acknowledge {i}')
        fb = plans[i]['tare']['previous_feedback']['execution']
        consumed = joins[i]['consumed_readback']
        check(fb and consumed and fb['stamp_ns']==(i+1)*DT and fb['source_version']==i
              and fb['path_stamp_ns']==consumed['nav_ack_ns']==i*DT
              and all(consumed[key]==value for key,value in fb.items())
              and error(consumed['entity_xyyaw'],step['odom_xyyaw'])<2.e-7,'missing next-pose feedback')
        d,a = step['signed_m'],step['turn_rad']
        check(isfinite(d) and isfinite(a) and not (d and a) and abs(d)<=.0600001 and abs(a)<=.1200001,
              'invalid physical increment')
        predicted = (t['x']+d*cos(t['yaw']),t['y']+d*sin(t['yaw']),t['yaw']+a)
        check(error(predicted,(step['x'],step['y'],step['yaw']))<2.e-7,'physical readback mismatch')
        if not nav['ok']:
            check(not d and not a,'movement after refusal')
            refused += 1
        else:
            check(step['source_plan_ns']==i*DT and nav['swept_hard_cells']==0 and nav['swept_unsupported_cells']==0,
                  'unverified step')
        zero += int(not d and not a)
        driven += abs(d)
        reverse += max(0.,-d)
    exits = None
    files = [trajectory,terminal_receipt,outgoing]+[out/k for k in ('request.json','inputs.json','parameters.json','decisions.jsonl',
             'terminal.json','native.jsonl','receipts.jsonl')]
    frozen_hashes = {str(path):sha256(path.read_bytes()).hexdigest() for path in files}
    if not before_seal:
        check(seal['chain']['stage']=='before_seal' and seal['chain']['sha256']==frozen_hashes
              and seal['journal_sha256']==frozen_hashes[str(out/'receipts.jsonl')],'bridge evidence changed after seal')
        exits = load(out/'exit.json')
        check(exits['all_reaped'] and exits['pids']==manifest['pids'],'unreaped process or PID mismatch')
        frozen_hashes.update({str(path):sha256(path.read_bytes()).hexdigest()
                              for path in (closed_path,seal_path,out/'exit.json')})
    return dict(scene=request['scene'],observations=N,intervals=N-1,sim_seconds=(N-1)*DT*1.e-9,
                native_groups=N//5,ungrouped=N%5,resets=resets,zero_steps=zero,refused_steps=refused,
                driven_m=driven,reverse_m=reverse,first_measured_m2=plans[0]['navigation']['measured_m2'],
                last_measured_m2=plans[-1]['navigation']['measured_m2'],statuses=status,states=states,
                terminal_issued=True,terminal_executed=False,stage='before_seal' if before_seal else 'closed',exit=exits,
                sha256=frozen_hashes)


def verify_bridge(out, root, count, frames, nav, sent):
    """Read-only TARE alternative to the four-policy verify_chain, after verify_store/verify_receipts."""
    out,root = Path(out),Path(root)
    check(count==N and len(nav)==len(frames)==N,'TARE requires the full 391-observation budget')
    report = validate(out,root/'feedback/terminal.json',before_seal=True)
    check(exact(sent,rows(root/'feedback/published_feedback.jsonl')),'changed feedback supplied to supervisor')
    for k,decision in enumerate(rows(out/'decisions.jsonl'),1):
        check(exact(decision['navigation'],nav[k-1]),'TARE and archived navigation replies diverge')
        for topic in ('/scout/ht','/scout/odom'):
            check(decision['cdr_sha256'][topic]==frames[str(k*DT)][topic]['sha256'],
                  'planner and recorder consumed different CDR')
    return report


if __name__=='__main__':
    cli = ArgumentParser(description=__doc__)
    cli.add_argument('output',type=Path)
    cli.add_argument('terminal_receipt',type=Path,help='controller feedback/terminal.json')
    args = cli.parse_args()
    print(json.dumps(validate(args.output,args.terminal_receipt),allow_nan=False,indent=2))
