"""Prefix-only query audit against two contemporaneous input recordings. No ROS imports."""
from pathlib import Path
import sys
DIR = Path(__file__).resolve().parent
sys.path[:0] = [str(DIR.parent),str(DIR.parents[1])]
from inputs import (OUT, HERE, SIM, CASES, Reader, sha, bind, compact, decode, PINS, next_motion)
from run import persist, clock, elapsed
from posterior import cold, sweep_audit
from planar_reference.four77_adapter.adapter import PROFILES, create, PATCH
from scout_navigation.engine import check_motion
from scout_navigation.motion import angle
from scout_navigation.work import BudgetExhausted
from collections import Counter
from contextlib import ExitStack
import argparse
import json
import math
import re
import zipfile

ROOT = OUT/'four77_adapter'
REG = '430a285cfbc7562da2e50d4a2e63c05cfa217625a99bbf87b8e4ae1cc03a094c'
BASE, OBS_SHA = SIM['tunnel193']
CON = BASE.with_name(BASE.name+'_consumer')
CON_SHA = '9bf84776cc2b3975b4020316364d850e44f0d1ed48429ca66b986c4ffde92cec'
WIRE_SHA = '877f78ef161f36073d8b50e284369a5734ae5d0c603c72bd8797450b4c403187'
ACT_SHA = '8db391a96b65f2ee5fc728af2665cc058c0507aff1aed724b960064f13023613'
PROTO_SHA = '16d3476fc1242450e971ccec5f6239d1c9bd7a72a5c879caa3cae9dfc1e516c9'
TICK = 100_000_000
EPS = 1.e-10
bind(ROOT/'REGISTERED.md',REG)


def sources():
    return {str(p.relative_to(HERE)):sha(p.read_bytes()) for d in (HERE,HERE/'post_smooth',DIR)
            for p in sorted(d.glob('*.py'))}


def sensors(stack):
    files = [(BASE,'rejection',OBS_SHA),(CON,'consumer',CON_SHA)]
    archives = [(stack.enter_context(zipfile.ZipFile(p/(s+'_cdr.zip'))),
                 json.loads(bind(p/(s+'_cdr.json'),h))['frames']) for p,s,h in files]
    for version in range(1,236):
        ts = TICK*version
        values = []
        for k in ('ht','odom'):
            packets = []
            for z,index in archives:
                binding = index[str(ts)]['/scout/'+k]
                assert binding['name']==f'{ts}/{k}.cdr'
                raw = z.read(binding['name'])
                assert sha(raw)==binding['sha256'] and len(raw)==binding['bytes']
                packets.append(raw)
            assert packets[0] == packets[1]
            values.append(packets[1])
        packet,p,gear,binding = decode(*values,ts)
        sensor = Reader(values[1])
        sensor.header(ts)
        assert sensor.text()=='base_footprint'
        x,y,z,i,j,k,w = sensor.take('7d')
        assert i==j==0.
        yield version, packet,p,gear,binding,(x,y,angle(2*math.atan2(k,w)))


def unpack_path(raw,ts):
    reader = Reader(raw)
    reader.header(ts)
    path = []
    for _ in range(reader.word()):
        reader.header(ts)
        x,y,z,i,j,k,w = reader.take('7d')
        assert i == j == 0. and abs(math.hypot(k,w)-1)<1.e-10
        path.append((x,y,angle(2*math.atan2(k,w))))
    assert reader.i == len(raw)
    return path


def unpack_status(raw):
    rdr = Reader(raw)
    n = rdr.word()
    end = rdr.i+n
    assert n>1 and len(raw)-end==(-end)%4 and raw[end-1]==0 and not any(raw[end:])
    return json.loads(raw[rdr.i:end-1])


class Reference:
    """Only the comparator sees the baseline Path/status and original command receipt."""
    def __init__(self,stack):
        self.z = stack.enter_context(zipfile.ZipFile(BASE/'wire.zip'))
        self.bindings = json.loads(bind(BASE/'wire_index.json',WIRE_SHA))
        self.actions = bind(BASE/'step_sha.jsonl',ACT_SHA).splitlines()
        assert len(self.actions)==236

    def compare_at(self,v):
        ts = v*TICK
        index = self.bindings[str(ts)]
        raw = {}
        for k in ('path','navigation_status'):
            buf = self.z.read(index[k]['name'])
            assert sha(buf)==index[k]['sha256']
            raw[k]=buf
        path = unpack_path(raw['path'],ts)
        row = unpack_status(raw['navigation_status'])
        assert row['version']==v and row['stamp_ns']==row['plan_ns']==row['map_ns']==ts
        # v+1 receipt holds the command issued at v. No later HT, odometry or point payload is read.
        receipt = json.loads(self.actions[v])
        act = receipt['action']
        assert compact(act) and sha(compact(act))==receipt['action_sha256']
        assert act['source_version']==v and act['source_plan_ns']==act['nav_ack_ns']==ts
        assert act['word']==row['word'] and act['ok']==row['ok'] and len(path)==row['path_poses']
        return row, path, (act['signed_m'],act['turn_rad']), receipt['action_sha256']


class Tracker:
    """Only advance the signed first motion on the currently observed pose."""
    def __init__(self):
        self.route, self.index, self.state = [],0,'idle'

    def compute(self, measured, path, ok):
        if not ok or not path:
            self.route, self.index, self.state = [],0,'stopped'
            return (0.,0.)
        if not (self.route==path and self.state=='tracking'):
            self.route = list(path)
            assert math.dist(measured[:2],path[0][:2]) <= .25
            self.index = int(len(path)>1 and math.dist(measured[:2],path[0][:2])<1.e-5
                             and abs(angle(measured[2]-path[0][2]))<1.e-5)
        self.index,ds,yaw = next_motion(measured,self.route,self.index,.6,1.2)
        self.state = 'tracking' if self.index<len(self.route) else 'reached'
        return ds,yaw


def same(a,b):
    return len(a)==len(b) and all(abs(x-y)<=EPS for x,y in zip(a,b))


def work(row):
    w = row['action_work']
    detail = row.get('direct_search',{})
    q = detail.get('queries',[])
    common = detail.get('common_stages',{})
    charge = dict(maintenance=w['maintenance'],per_goal=sum(z['requests'] for z in q),
                  nominations_and_screen=sum(z['requests'] for z in common.values()))
    charge['remaining_replay_or_return_and_successor'] = w['requests']-sum(charge.values())
    assert min(charge.values())>=0 and sum(charge.values())==w['requests']<=w['limit']==16384
    assert detail.get('scalar_builds',0) <= 1
    assert detail.get('spent',0)==sum(z['pops'] for z in q)<=200000
    assert detail.get('sight_pairs',0)==sum(z.get('sight_work',{}).get('pairs',0) for z in q)<=200000
    assert detail.get('sight_atoms',0)==sum(z.get('sight_work',{}).get('atoms',0) for z in q)<=2000000
    return charge


def runner(folder,profile):
    cold()
    goal = CASES['tunnel193'][1]
    planner = create(','.join(map(str,goal)),profile)
    local, other = Tracker(), Tracker()
    plan_diff = switch = None
    counts = Counter()
    totals = Counter()
    stream_hash = []
    high = (0,0)
    with ExitStack() as stack:
        packets = sensors(stack)
        old = Reference(stack)
        output = stack.enter_context((folder/(profile+'.jsonl')).open('xb'))
        for v, packet,p,gear,binding,physical in packets:
            ts = v*TICK
            assert len(stream_hash)+1==v
            stream_hash.append(binding)
            start = clock()
            try:
                planner.ingest(packet,p,gear=gear)
            except BudgetExhausted:
                row=dict(status='work_budget',ok=False,version=v,stage='maintenance',word='',
                         action_work=planner.mission.layer.report())
            else:
                row = planner.plan()
                planner.issued_ns,planner.issued_version = ts,v
            time = elapsed(start)
            assert row['version']==v and planner.mission.ns==ts
            assert row['ok'] == bool(planner.path)
            points = [(x,y,angle(2*math.atan2(math.sin(w/2),math.cos(w/2)))) for x,y,w in planner.path]
            command = local.compute(physical,points,row['ok'])
            check = None
            if row['ok']:
                check = sweep_audit(planner.mission.layer, dict(points=planner.path,word=planner.word))
                assert check['ok'] and check['directional_gates']==row['directional_gates']
                assert check_motion(planner.mission.layer,planner.measured,command)[0]=='ok'
            # The original output can only be opened after the new command has been determined.
            prior, path, issued, receipt = old.compare_at(v)
            assert same(prior['measured_pose'],planner.measured)
            for field in ('direct','measured_cells','observed_cells','veto','scored','untraversed_cells','grid_root'):
                if field in row:
                    assert compact(row[field]) == compact(prior[field]), (v,field)
            official = other.compute(physical,path,prior['ok'])
            assert same(official,issued), (v,official,issued)
            path_matches = (prior['word']==row['word'] and len(points)==len(path)
                            and all(same(a,b) for a,b in zip(points,path)))
            consent = row['ok']==prior['ok']
            cmd_matches = same(issued,command)
            comparison = dict(version=v, original_status=prior['status'], old_ok=prior['ok'],
                              old_word=prior['word'],old_prefix=prior.get('prefix_source'),
                              old_target=prior.get('intermediate_target'), old_path_sha256=sha(compact(path)),
                              original_issued=issued, candidate_preview=command, signed_receipt_digest=receipt,
                              same_route=path_matches, same_permission=consent, same_control=cmd_matches)
            if not path_matches and plan_diff is None:
                plan_diff = v
            if not consent or not cmd_matches:
                switch = v
            if not switch and row['ok']:
                assert planner.feedback(local.state,ts,v)
            account = work(row)
            log = dict(v=v,input=binding,verdict=row,points=points,comparison=comparison,sweep=check,
                       details=planner.graph.details if planner.graph is not None else [],account=account,
                       timing=time, local_tracker_state=local.state, original_tracker_state=other.state)
            output.write(compact(log)+b'\n')
            output.flush()
            counts[row['status']] += 1
            high = max(high,(row['action_work']['requests'],v))
            totals.update(account)
            d = row.get('direct_search',{})
            totals.update({k:d.get(k,0) for k in ('scalar_builds','scalar_reuses','spent','sight_pairs','sight_atoms')})
            if switch or not row.get('revalidated') or v%25==0:
                print(profile,v,row['status'],row.get('prefix_source'),row['action_work']['requests'],
                      d.get('scalar_builds'),d.get('scalar_reuses'),path_matches,command,issued,flush=True)
            if switch:
                break
    assert switch is not None or v == 235
    return dict(profile=profile, last_input=v, same_control_and_permission_until=(v-1 if switch else v),
                first_path_difference=plan_diff, first_permission_or_control_difference=switch, last=comparison,
                end='first_control_or_permission_difference' if switch else 'baseline_inputs_exhausted',
                input_prefix_sha256=sha(compact(stream_hash)), totals=dict(totals), counts=dict(counts),
                peak_requests_and_version=high, hardware_or_simulation=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',required=True)
    args=p.parse_args()
    assert re.fullmatch('[A-Za-z0-9_-]+',args.out)
    f=ROOT/args.out
    f.mkdir()
    proto=json.loads(bind(BASE/'protocol.json',PROTO_SHA))
    assert proto['goal']==list(CASES['tunnel193'][1]) and proto['limit']==16384 and proto['arm']=='baseline'
    manifest=dict(registration=REG, sources=sources(), four77=PINS, observer=OBS_SHA, consumer=CON_SHA,
                  control=ACT_SHA, protocol=PROTO_SHA, wire=WIRE_SHA)
    persist(f/'source.json',manifest)
    (f/'engine.patch').write_text(PATCH)
    results=[]
    for profile in PROFILES:
        item=runner(f,profile)
        persist(f/(profile+'.json'),item)
        results.append(item)
    assert manifest['sources']==sources() and not ({'rclpy','cupy','torch'} & set(sys.modules))
    persist(f/'complete.json',dict(results=results,hashes={p.name:sha(p.read_bytes()) for p in sorted(f.iterdir())}))


if __name__=='__main__':
    main()
