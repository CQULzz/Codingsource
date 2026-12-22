"""Audit raw ROS field order, labelled direction and front-offset geometry.

Only evaluates already recorded HT packets and movement templates. This
checks the software contract, not the training interpretation of reverse.
"""
from argparse import ArgumentParser
from hashlib import sha256
import json
from math import atan2,cos,floor,pi,sin
from pathlib import Path
from zipfile import ZipFile
import numpy as np
from rclpy.serialization import deserialize_message
from grid_map_msgs.msg import GridMap

from scout_navigation import lattice as T
from scout_navigation.messages import decode_grid
from scout_navigation.motion import template,yawbin,centre
from readers import enumerate_readers


def run(folder,versions):
    directions=[]
    for h,(dx,dy) in enumerate(T.V):
        yaw=atan2(dy,dx)
        k=floor(yaw*4/pi+.5)%8
        front=(round(.485*cos(k*pi/4)/T.S),round(.485*sin(k*pi/4)/T.S))
        assert k==T.BIN[h]==yawbin(yaw) and front==T.OFF[k]
        tests={}
        for cmd in T.CMDS:
            x,y,j=T.step((0,0,h),cmd)
            end=x*T.S,y*T.S,T.TH[j]
            independent=enumerate_readers((0.,0.,yaw),end,cmd)
            _,readers,cells=template(h,cmd)
            assert set(readers)==independent
            assert all(q[:2] in cells and centre(q) in cells for q in readers)
            if cmd in "FR":
                assert all(q[2:]==(k,50) for q in readers)
                assert (*front,k,50) in readers and (front[0]+x,front[1]+y,k,50) in readers
            else:
                assert all(q[3]==65 for q in readers)
            tests[cmd]=dict(end=(x,y,j),gates=readers)
        directions.append(dict(h=h,yaw=yaw,channel=k,front=front,actions=tests))
    manifest=json.loads((folder/"rejection_cdr.json").read_text())
    pages=[]
    with ZipFile(folder/"rejection_cdr.zip") as z:
        for i in versions:
            meta=manifest["frames"][str(i*100000000)]["/scout/ht"]
            buf=z.read(meta["name"])
            assert sha256(buf).hexdigest()==meta["sha256"]
            msg=deserialize_message(buf,GridMap)
            data=decode_grid(msg)
            assert int(data["ns"])==i*100000000 and msg.header.frame_id=="map"
            ref=data["v"]&data["ph"]&~data["ob"]
            assert np.isfinite(data["s"][:,ref]).all() and np.isnan(data["s"][:,~ref]).all()
            ix,iy=(round(a/T.S)+120 for a in data["xy"][:2])
            for k in range(8):
                raw=np.asarray(msg.data[msg.layers.index("s"+str(k))].data)
                assert raw.shape==(241*241,)
                # GridMap column-major wire order. Recover each world cell
                # independently of the ROS decoder's reshape and transpose.
                x,y=np.nonzero(ref)
                world_x,world_y=ix-x,iy-y
                flat=(iy-world_y)*241+(ix-world_x)
                assert np.array_equal(raw[flat],data["s"][k,x,y])
            pages.append(dict(version=i,sha256=meta["sha256"],scored=int(ref.sum()),
                              finite_channels=8*int(ref.sum()),empty_channels=8*int((~ref).sum())))
    return dict(scope="ROS mapping and engineering thresholds only, no reverse-dynamics guarantee",
                run=folder.name,pages=pages,directions=directions)


if __name__=="__main__":
    p=ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("versions",nargs="+",type=int)
    a=p.parse_args()
    print(json.dumps(run(a.folder,a.versions),indent=2,allow_nan=False))
