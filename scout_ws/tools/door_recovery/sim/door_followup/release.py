"""Only confirm release for the five processes whose exact PIDs this launch logged."""
import datetime
import json
import re
from pathlib import Path


def confirm(folder):
    lines=(folder/'launch.log').read_text(errors='replace').splitlines()
    started={}
    exited={}
    ends=[]
    for line in lines:
        for label,output in (('process started with pid',started),('process has finished cleanly',exited)):
            if label not in line:
                continue
            hit=re.search(r'\[(execute_path\.py|perception|planner|audit|gzserver)-\d+\]: .*?\[(?:pid )?(\d+)\]',line)
            if hit is None:
                continue
            name,pid=hit.groups()
            if name in output:
                raise ValueError('Repeated process launch or exit')
            output[name]=int(pid)
            if output is exited:
                ends.append(line)
    expected={'gzserver','execute_path.py','perception','planner','audit'}
    if set(started)!=expected or started!=exited or any(Path('/proc',str(pid)).exists() for pid in started.values()):
        raise ValueError(f'Release not verified. Starts {started} vs clean exits {exited}')
    return dict(checked_at=datetime.datetime.now().astimezone().isoformat(),domain=77,owned_simulations_running=0,
                GPU_use_released=True,confirmed_pids=started,process_exits=ends)
