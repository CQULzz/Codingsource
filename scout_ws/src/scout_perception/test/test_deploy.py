"""No ROS, CUDA, external assets or live devices required."""
from hashlib import sha256
from pathlib import Path
import sqlite3

import pytest

from scout_perception import runtime as rt, check_assets as check, upstream as pins


def test_existing_layout_and_external_weights(tmp_path, monkeypatch):
    monkeypatch.delenv('SCOUT_MAPPER_WEIGHTS', raising=False)
    assert rt.mapper_weights(tmp_path) == tmp_path / pins.BASE / '../../config/core/weights.dat'
    external = tmp_path/'elsewhere'/'weights.dat'
    monkeypatch.setenv('SCOUT_MAPPER_WEIGHTS', str(external))
    assert rt.mapper_weights(tmp_path) == external
    assert check.check_file(Path(rt.__file__).with_name('mapper.json'), pins.PROFILE)
    with pytest.raises(ValueError, match='SHA256'):
        check.check_file(Path(rt.__file__).with_name('mapper.json'), pins.AUX)


def test_venv_then_original_bundle(tmp_path, monkeypatch):
    monkeypatch.setattr(rt, 'GPU', tmp_path)
    monkeypatch.setenv('PYTHONPATH', '/existing/ros')
    monkeypatch.setenv('LD_LIBRARY_PATH', '/existing/libs')
    for base in (tmp_path, tmp_path/'env'):
        site = base/'lib/python3.10/site-packages'
        (site/'torch/lib').mkdir(parents=True)
        env = rt.gpu_env()
        assert env['PYTHONPATH'] == f'{site}:/existing/ros'
        assert env['LD_LIBRARY_PATH'].split(':')[0] == str(site/'torch/lib')
        assert env['LD_LIBRARY_PATH'].endswith(':/existing/libs')


def test_missing_inputs_reported_together(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(rt, 'RAW', tmp_path)
    monkeypatch.setenv('SCOUT_GPU_ENV', str(tmp_path))
    monkeypatch.setattr(rt, 'GPU', tmp_path)
    monkeypatch.setenv('SCOUT_MAPPER_WEIGHTS', str(tmp_path/'missing.dat'))
    monkeypatch.setattr(check, 'dependencies', lambda _: [('Python torch', None)])
    assert check.main(['--weights', str(tmp_path/'missing.pth'), '--bag', str(tmp_path)]) == 1
    err = capsys.readouterr().err
    for name in list(pins.PINS) + ['SCOUT_GPU_ENV', 'missing.dat', 'missing.pth', 'metadata.yaml', 'Python torch']:
        assert name in err


def test_recording_schema_read_only(tmp_path):
    path = tmp_path/rt.OCTOBER_BAG.name
    path.mkdir()
    (path/'metadata.yaml').write_text('fixture')
    with pytest.raises(ValueError, match='recording october'):
        check.check_bag(path, False, True)
    with pytest.raises(ValueError, match='SHA256'):
        check.check_bag(path, True, True)
    folder = tmp_path/'september'
    folder.mkdir()
    (folder/'metadata.yaml').write_text('fixture')
    db = folder/'fixture.db3'
    con = sqlite3.connect(db)
    try:
        con.execute('CREATE TABLE topics(name TEXT,type TEXT,serialization_format TEXT)')
        con.executemany("INSERT INTO topics VALUES (?,?, 'cdr')",
                        [('/rslidar_points','sensor_msgs/msg/PointCloud2'),
                         ('/fixposition/odometry_enu','nav_msgs/msg/Odometry')])
        con.commit()
        with pytest.raises(ValueError, match='/tf_static'):
            check.check_bag(folder, False, False)
        con.execute("INSERT INTO topics VALUES ('/tf_static', 'tf2_msgs/msg/TFMessage', 'cdr')")
        con.commit()
    finally:
        con.close()
    before = sha256(db.read_bytes()).hexdigest()
    assert str(db) in check.check_bag(folder, False, False)
    assert sha256(db.read_bytes()).hexdigest() == before
    assert set(folder.iterdir()) == {db, folder/'metadata.yaml'}


def test_scene_specific_inputs(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(rt, 'RAW', tmp_path)
    monkeypatch.setenv('SCOUT_MAPPER_WEIGHTS', str(tmp_path/'absent'))
    monkeypatch.setattr(check, 'dependencies', lambda _: [])
    for profile in ('auto', 't119'):
        assert check.main(['--source', 'sim', '--weights', str(tmp_path/'missing.pth'),
                           '--variance-profile', profile]) == 1
        err = capsys.readouterr().err
        assert ('core_param.yaml' in err) == (profile == 'auto')
        assert '--bag' not in err
    with pytest.raises(SystemExit):
        check.main(['--source', 'sim', '--recording', 'october'])
