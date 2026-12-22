"""Loss-injection test using only archived real simulation packets. No online data is written."""
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile
import json
from async_history import AsyncHistory,TraceTail
from history import TICK
from packets import raw_pairs

case=Path(__file__).resolve().parents[1]/'indoor_door_baseline01'
report={'scope':'Offline queue and trace tests using real recorded bytes. No additional simulation.'}
with TemporaryDirectory(dir='/tmp/scout77dev') as tmp:
    root=Path(tmp)
    writer=AsyncHistory(root)
    original={}
    for i,pair in enumerate(raw_pairs(case/'rejection_cdr.zip'),1):
        if i>30:
            break
        if i==7:
            continue
        for k,v in sorted(pair.items()):
            if i==9 and k=='/scout/odom':
                continue
            writer.receive(k,v)
        if i%4==0:
            writer.queue.join()
        if i!=9:
            original[i]=pair
    result=writer.close()
    assert result['continuous_pairs']==6 and result['paired_frames']==28
    assert writer.stop is None and result['archive_paused'] is None
    with ZipFile(root/'rejection_cdr.zip') as z:
        for i,pair in original.items():
            for k,v in pair.items():
                assert z.read(f"{i*TICK}/{k.split('/')[-1]}.cdr")==v
    report.update(continuous_before_deliberate_gap=6,original_pairs_recovered=28,
                  final_pair_checked=30,sidecar_stopped_controller=False)
    nav={r['result']['stamp_ns']:r['result'] for r in map(json.loads,(case/'audit.jsonl').open())
         if r['topic']=='navigation_status'}
    path=root/'trace.jsonl'
    tail=TraceTail(path)
    with path.open('wb') as out:
        for i,q in enumerate(map(json.loads,(case/'trajectory.jsonl').open())):
            q['source_status']=nav.get(q['nav_ack_ns'])
            b=json.dumps(q).encode()
            out.write(b[:-2]);out.flush()
            tail.poll()
            assert len(tail.rows)==i
            out.write(b[-2:]+b'\n');out.flush()
            tail.poll()
            assert len(tail.rows)==i+1 and len(tail.reports)==i
    report.update(retained_acks=len(tail.reports),readbacks=len(tail.rows))
print(json.dumps(report,indent=2))
