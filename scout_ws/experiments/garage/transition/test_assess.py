"""Lightweight cross-checks on independent historical inputs; never construct a run."""
import gzip
import json
from contextlib import closing
import sqlite3
import tempfile
from pathlib import Path
import numpy as np
from assess import DATA, P, c, need, sha, load, section, strip_hits, packet, Grids, finish_check, STEP
from study import launch_state
from test_capture import TURN, TIME, E

def reject(fn):
    try:fn()
    except ValueError as exc:return str(exc)
    raise AssertionError('incorrectly accepted')

def run():
    import rclpy
    need(not rclpy.ok(),'DDS context is forbidden')
    cpu=P/'contact_cpu.npz'
    need(sha(cpu)==load(P/'contact_cpu.json')['arrays_sha256'],'changed CPU material')
    with np.load(cpu) as z:
        p=z['poses']
        result=section(p,p[0,:2])
    need([e['from_side'] for e in result['overlap_events']]==['flat','grade'] and
         all(e['certified_finite_crossing'] for e in result['overlap_events']),'old section directions')
    # A true truncated prefix ends inside the shared edge. No interpolation into the missing tail.
    cut=section(p[:1701],p[0,:2])
    need(cut['overlap_events'][-1]['classification']=='incomplete','uncleared car')
    ref=load(DATA/'scan20.json')
    path=Path(ref['file'])
    need(sha(path)==ref['sha256'],'old scan changed')
    v=8
    with closing(sqlite3.connect(path.as_uri()+'?mode=ro&immutable=1',uri=True)) as db:
        (blob,),=db.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/scout/points' AND m.timestamp=?",(v*STEP,)).fetchall()
    hits,_=packet(blob,v*STEP)
    old=strip_hits(hits['xyz'],np.array(ref['old_origin_m']))
    need(all(old[k]==ref['frames'][v-1]['outside_old_prior_y'][k]['returns']>0 for k in old),'old side counts')
    journal=TURN/'records.jsonl'
    need(sha(journal)==TIME,'old turn changed')
    rows=[json.loads(l) for l in journal.read_bytes().splitlines()]
    schema=c.types()
    grids=Grids(np.array([40.,39.]))
    history=[]
    for v in (1,2):
        pair={}
        for name in ('ht',c.NAV):
            row,=[r for r in rows if r['version']==v and r['topic']==name]
            raw=gzip.decompress((TURN/row['file']).read_bytes())
            need(c.digest(raw)==row['cdr_sha256'],'old message digest')
            pair[name]=c.check_payload(name,raw,v*STEP,schema)
        grid=grids.add(pair['ht'])
        nav=json.loads(pair[c.NAV].data)
        need(nav['measured_cells']==grid['me_union'],'old HT history')
        history.append(dict(v=v,me=grid['me'],fresh=grid['fresh'],me_union=grid['me_union'],
                            executed_prior=nav['executed_prior_cells'],executed_direct=nav['executed_measured_cells']))
    f=json.loads((E/'turn32x24_01/finish.log').read_text().removeprefix('GARAGE_DONE '))
    nav=next(json.loads(l)['result'] for l in (E/'turn32x24_01/navigation.jsonl').read_text().splitlines()
             if json.loads(l)['topic']==c.NAV and json.loads(l)['result']['version']==f['frames'])
    foreign=reject(lambda:finish_check(f,nav,np.array(f['map_xyz']+f['rpy']),f['frames']))
    # Truth table for the pure status classifier. No process, trial, fake release or flight input.
    with tempfile.TemporaryDirectory() as td:
        root=Path(td)
        def state(driver):return launch_state(root,root/'run',driver)
        no_receipt=reject(lambda:state(None))
        driver={'children':{'capture':{'exit':None}},'failure':'preflight'}
        no_exit=reject(lambda:state(driver))
        driver['children']['capture']['exit']=2
        need(state(driver)=='not_started','preflight-only case')
        (root/'launch.log').touch()
        ambiguous=reject(lambda:state(driver))
    need(not rclpy.ok(),'offline only')
    return dict(ok=True,ros_context=False,source_sha256={n:sha(Path(__file__).with_name(n))
                for n in ('assess.py','study.py','test_assess.py')},source_scope='Separate CPU controls and old CDR excerpts. No trial or replay.',
                original_cpu_world=result,partial_end=cut['overlap_events'][-1],
                old_scan_v8_raw_outside_bands=old,old_turn_first_two=history,
                rejected=dict(foreign_goal=foreign,no_driver=no_receipt,unknown_capture_exit=no_exit,
                              ambiguous_launch=ambiguous))
if __name__=='__main__':print(json.dumps(run(),allow_nan=False,indent=2))
