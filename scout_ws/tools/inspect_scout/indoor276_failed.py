"""Failure-only record, never promote diagnostic readbacks to a paired result."""
from collections import Counter
from math import dist,fsum,remainder,tau
from pathlib import Path
import json,re
from draw import WS,OUT,require
from door_run import digest
from tunnel193_run import write

REF=WS/'evidence/navigation/indoor276_remaining'
ORIG=Path('/mnt/data/scout_research_20261219/sim77_four_v32/indoor276_repair_pair01')


def run():
    a,b=[REF/x for x in ('repair_failed_exit.json','repair_check01.json')]
    fail,check=[json.loads(p.read_bytes()) for p in (a,b)]
    require(not fail['accepted'] and not fail['batch_completed'] and not check['accepted']
        and check['terminal_success'] is None and check['paired_differences'] is None
        and fail['not_started']==['direct_hybrid','full_grid']
        and fail['GPU_use_released'] and fail['lock_released'] and not fail['owned_simulations_running']
        and all(digest(ORIG/k)==h for k,h in fail['sha256'].items()),'failed original batch')
    log=(ORIG/'launch.log').read_text(errors='replace')
    deaths={k:[int(pid),int(code)] for k,pid,code in re.findall(
          r'\[(\S+)-\d+\]: process has died \[pid (\d+), exit code (-?\d+)',log)}
    require(deaths==fail['failed'] and {k:z[1] for k,z in deaths.items()}==dict(planner=1,perception=1,gzserver=-9)
          and fail['original_driver_rc']==fail['original_close_rc']==1,'shutdown failure')
    t,r=([json.loads(x) for x in (ORIG/(k+'.jsonl')).read_bytes().splitlines()] for k in ('trajectory','receipts'))
    require(len(t)==308 and len(r)==307 and check['unpaired_final_odom_only'],'unpaired final readback')
    for v,(p,q,z) in enumerate(zip(t[:-1],t[1:],r,strict=True),1):
        s=z['result']
        require(q['source_status']==s and s['version']==v==q['source_version'] and
            s['stamp_ns']==q['source_plan_ns']==q['nav_ack_ns']==p['stamp_ns']==v*100000000
            and q['stamp_ns']==(v+1)*100000000 and
            abs(dist(p['odom_xyyaw'][:2],q['odom_xyyaw'][:2])-abs(q['signed_m']))<1e-7 and
            abs(remainder(q['yaw']-p['yaw'],tau)-q['turn_rad'])<1e-7 and
            s['search_profile']=='repair' and s['repair_attempts']==s['repair_connections']==0,'readback and decision')
    end=t[-1]['odom_xyyaw'];goal=r[-1]['result']['target']
    status=Counter(z['result']['status'] for z in r)
    distance=fsum(abs(q['signed_m']) for q in t[1:]);rev=fsum(max(0,-q['signed_m']) for q in t[1:])
    require(end==check['end'] and dist(end,goal)<1e-9 and status==check['status'] and status['at_goal']==7
        and abs(check['geometry']['distance_m']-distance)<1e-7 and abs(check['reverse_m']-rev)<1e-7 and
        all(s['result']['status']=='at_goal' for s in r[-7:]),'reported terminal pose')
    out=dict(accepted=False,terminal_success=None,paired_differences=None,
        scope='Readbacks reached the goal pose. Original launch shutdown failed. No accepted study or paired result.',
        source=str(ORIG),references={str(p.relative_to(WS)):digest(p) for p in (a,b)},files=fail['sha256'],
        decisions=len(r),entity_readbacks=len(t),unpaired_last_odom=True,goal=goal,observed_end=end,
        distance_m=distance,reverse_m=rev,status=status,repair_attempts=0,
        failed_processes=deaths,original_driver_rc=1,original_close_rc=1,not_started=fail['not_started'],
        absent_at_failure=fail['absent'],resources_released=True)
    write(OUT/'indoor276_repair_failure.json',out)
    print('diagnostic only',end,distance,rev,status)
if __name__=='__main__':run()
