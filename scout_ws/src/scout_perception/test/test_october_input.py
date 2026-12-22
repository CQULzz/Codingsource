"""Calibration tests use only the October recording's real transforms and vehicle model."""
from contextlib import closing
from pathlib import Path
import sqlite3

import numpy as np
import pytest
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from scout_perception.bag import matrix

from october_input import BAG, META, digest, sensor_model


@pytest.fixture(scope='module')
def native_october():
    if not BAG.is_dir():
        pytest.skip('requires local October bag')
    assert digest(BAG/'metadata.yaml')==META
    path,=Path(BAG).glob('*.db3')
    transforms={}
    with closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as c:
        desc,=c.execute("SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/robot_description')").fetchone()
        for raw, in c.execute("SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/tf_static')"):
            for t in deserialize_message(raw,TFMessage).transforms:
                transforms[t.header.frame_id,t.child_frame_id]=matrix(t.transform.rotation,t.transform.translation)
    return deserialize_message(desc,String).data,transforms


def test_footpoint_closure(native_october):
    a,b,report=sensor_model(*native_october)
    assert report['urdf_fixed_edges']==16
    assert np.allclose(np.asarray(report['base_link_from_foot'])[:3,3],[.249,0.,0.],atol=1.e-12,rtol=0)
    assert np.allclose((a@b)[:3,3],[-.0280158179045505,0.,.126],atol=1.e-12,rtol=0)


def test_cannot_borrow_missing_calibration(native_october):
    desc,edges=native_october
    for edge in edges:
        if edge==('map','viewer'):
            continue
        with pytest.raises(ValueError,match='missing or repeated'):
            sensor_model(desc,{k:v for k,v in edges.items() if k!=edge})


def test_rejects_mismatched_lidar_alias(native_october):
    desc,edges=native_october
    wrong=dict(edges)
    wrong['rs_helios_link','rslidar']=edges['sensor_kit_base_link','rs_helios_link']
    with pytest.raises(ValueError,match='URDF / TF mismatch'):
        sensor_model(desc,wrong)
