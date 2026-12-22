"""Offline validation. No simulator, ROS node, GPU inference or planning."""
from pathlib import Path
from tempfile import TemporaryDirectory
from contextlib import closing
from argparse import ArgumentParser
import json
import sqlite3
from zipfile import ZipFile
from hashlib import sha256
import math
from history import History, TICK, ledger
from packets import observations, stamp, digest


def check(folder):
    trace=folder/'trajectory.jsonl'
    info=json.loads((folder/'history.json').read_text())
    for name,expected in info['sha256'].items():
        if digest(folder/name)!=expected:
            raise ValueError('Hash mismatch: '+name)
    poses={r['stamp_ns']:r for r in map(json.loads,trace.open())}
    n=0
    worst_xy=worst_yaw=0.
    for packet,pose,_ in observations(folder/'rejection_cdr.zip'):
        n+=1
        assert packet['ns']==n*TICK
        q=poses[packet['ns']]
        worst_xy=max(worst_xy,math.dist((q['x'],q['y']),pose[:2]))
        worst_yaw=max(worst_yaw,abs(math.remainder(pose[2]-q['yaw'],math.tau)))
    assert n==info.get('continuous_pairs',info['paired_frames'])
    assert n>0 or not info['all_reports_replayable']
    assert worst_xy<1.e-6 and worst_yaw<1.e-6
    if n!=info['paired_frames']:
        manifest=json.loads((folder/'rejection_cdr.json').read_text())
        with ZipFile(folder/'rejection_cdr.zip') as db:
            for t,pair in manifest['frames'].items():
                if int(t)<=n*TICK:
                    continue
                for m in pair.values():
                    packet=db.read(m['name'])
                    assert stamp(packet)==int(t) and sha256(packet).hexdigest()==m['sha256']
    return dict(pairs=n,first_ns=TICK if n else None,last_ns=n*TICK,archive_bytes=info['archive_bytes'],
                max_xy_error_m=worst_xy,max_yaw_error_rad=worst_yaw,all_file_hashes_match=True,
                complete_archive=n==info['paired_frames'] and info['all_reports_replayable'],
                every_raw_message_sha256_and_stamp_checked=True,unacknowledged_entity_ns=info['unacknowledged_entity_ns'])


def test(src):
    with TemporaryDirectory(dir='/tmp/scout77dev') as tmp:
        folder=Path(tmp)
        rec=History(folder)
        db3=src/'observations/observations_0.db3'
        with closing(sqlite3.connect(db3.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as db:
            sql="""SELECT t.name,m.data FROM messages m JOIN topics t ON m.topic_id=t.id
                   WHERE t.name IN ('/scout/odom','/scout/ht') ORDER BY m.id"""
            for name,raw in db.execute(sql):
                if stamp(raw)<=13*TICK:
                    rec.receive(name,raw)
                if len(rec.writer.rows)==13:
                    break
        stats=rec.close()
        for name in ('audit.jsonl','trajectory.jsonl'):
            with (folder/name).open('w') as out:
                for line in (src/name).open():
                    r=json.loads(line)
                    if name.startswith('audit') and r['topic']!='navigation_status':
                        continue
                    if r.get('result',r)['stamp_ns']<=13*TICK:
                        out.write(line)
        stats.update(ledger(folder))
        (folder/'history.json').write_text(json.dumps(stats))
        return dict(source=str(src),scope='Existing logs only. No additional execution.',**check(folder))


if __name__=='__main__':
    p=ArgumentParser()
    p.add_argument('folder',type=Path)
    p.add_argument('--offline-test',action='store_true')
    args=p.parse_args()
    print(json.dumps((test if args.offline_test else check)(args.folder),indent=2))
