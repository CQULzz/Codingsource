"""Expand launch substitutions and inspect planner parameters without starting nodes."""
import os
from pathlib import Path

import pytest
import yaml
from launch.utilities import perform_substitutions


@pytest.mark.parametrize('mode',['replay','navigation','exploration'])
def test_ports_launch(mode,monkeypatch,tmp_path):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from launch_ros.actions import Node
    from scout_bringup.launch_system import replay, simulation
    monkeypatch.setattr(os,'environ',os.environ.copy())
    monkeypatch.setenv('SCOUT_CACHE_DIR',str(tmp_path/'cache'))
    monkeypatch.delenv('ROS_DISCOVERY_SERVER',raising=False)
    ctx=LaunchContext()
    ctx.launch_configurations['update_profile']='ports'
    desc=replay() if mode=='replay' else simulation(mode)
    for item in desc.entities:
        if isinstance(item,Node):
            assert item.node_package == 'scout_navigation'
            item._perform_substitutions(ctx)
            cfg, = [perform_substitutions(ctx, arg) for arg in item.cmd
                    if any('launch_params_' in str(getattr(v, 'text', '')) for v in arg)]
            params = next(iter(yaml.safe_load(Path(cfg).read_bytes()).values()))['ros__parameters']
            assert params['update_profile'] == 'ports' and params['search_profile'] == 'baseline'
            assert params['sim_prior'] is (mode != 'replay')
            assert params['mode'] == ('navigation' if mode == 'replay' else mode)
            return
        assert isinstance(item,(DeclareLaunchArgument,OpaqueFunction))
        for sub in item.execute(ctx) or []:
            assert not isinstance(sub,Node)
            sub.execute(ctx)
    pytest.fail('planner action missing')
