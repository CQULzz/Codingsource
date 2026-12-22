#!/usr/bin/env python3
"""Capture the exact launch arguments and local implementation hashes, not assets."""
import hashlib
import json
from pathlib import Path
import sys


def save(directory, mode, arguments, assets):
    here = Path(__file__).resolve().parent
    ws = here.parents[1]
    sources = [here / name for name in (
        'build.sh', 'run.sh', 'garage.launch.py', 'metadata.py', 'tracker.py', 'display.py',
        'observe.py', 'lane.py', 'bridge.hpp',
        'contact.hpp', 'world.cpp', 'ros_port.cpp', '.build/libgarage_aede.so')]
    sources.append(ws / 'src/scout_sim/scripts/execute_path.py')
    if mode in ('navigation', 'exploration'):
        import importlib.util
        for pkg, files in (
                ('scout_perception', ('gpu.py', 'fusion121.py', 'local_plane.py', 'node.py')),
                ('scout_navigation', ('engine.py', 'node.py', 'terrain.py', 'storage.py', 'prior.py',
                                      'roadmap.py', 'lattice.py', 'motion.py', 'messages.py')),
                ('scout_bringup', ('audit.py',))):
            folder = Path(importlib.util.find_spec(pkg).origin).resolve().parent
            sources.extend(folder / f for f in files)
            if pkg == 'scout_navigation':
                # Include optional policies only when configured. Historical
                # progress runs may use an older package without probe.py.
                profile = arguments.get('prefix_profile', 'progress')
                if profile != 'progress':
                    sources.append(folder/'detour.py')
                if profile == 'probe':
                    sources.append(folder/'probe.py')
            # Retain the full local Python implementation digest for paired
            # trials, including connector, update and ROS transport modules.
            if arguments.get('direction_audit', 'false').lower() in ('true', '1'):
                sources.extend(sorted(folder.glob('*.py')))
    hashes = {str(s.relative_to(ws) if s.is_relative_to(ws) else s):
              hashlib.sha256(s.read_bytes()).hexdigest() for s in sources}
    values = dict(mode=mode, domain_id=79, localhost_only=True, python=sys.executable,
                  arguments=arguments, code_sha256=hashes, assets_sha256=assets)
    with (directory / 'run.json').open('x') as stream:
        json.dump(values, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
