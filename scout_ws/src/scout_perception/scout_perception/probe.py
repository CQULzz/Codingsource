"""Recompute a bounded bag prefix on the GPU and export real NPZ frames."""
import argparse
from pathlib import Path
import json
import numpy as np
from .bag import frames, xyz, time_ns
from .runtime import RAW, BAG, WEIGHTS
from .gpu import Pipeline


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out', type=Path)
    parser.add_argument('--bag', type=Path, default=BAG)
    parser.add_argument('--frames', type=int, default=10)
    parser.add_argument('--every', type=int, default=10)
    parser.add_argument('--name', default='')
    args = parser.parse_args()
    args.out = args.out / args.name
    args.out.mkdir(parents=True, exist_ok=True)
    pipe = Pipeline(RAW, WEIGHTS)
    print(json.dumps({**pipe.info,'bag':str(args.bag)}),flush=True)
    for i,(cloud,base,lidar,origin,span) in enumerate(frames(args.bag),1):
        data,_,metrics = pipe.step(time_ns(cloud),xyz(cloud),base,lidar)
        print(json.dumps(dict(metrics,frame=i,root_m=data['root_m'].tolist())),flush=True)
        if i==1 or i%args.every==0 or i==args.frames:
            np.savez_compressed(args.out / f'frame_{i:04}.npz', **data, base=base, lidar=lidar,
                                enu_origin=origin, pose_ns=span)
        if i >= args.frames:
            break


if __name__ == '__main__':
    main()
