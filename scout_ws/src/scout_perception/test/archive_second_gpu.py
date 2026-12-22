"""Isolated replay diagnostic tap. All perception and inference use the installed GPU pipeline."""
import os
from pathlib import Path
import json
import numpy as np
from scout_perception.runtime import RAW
from scout_perception import upstream as native
from scout_perception import gpu, node


def main():
    folder=Path(os.environ['SCOUT_REAL86_OUTPUT'])
    if (folder.resolve(strict=True)!=folder or folder.parent!=Path('/mnt/data/scout_research_20261219')
        or not folder.name.startswith('real86.') or os.getenv('ROS_DOMAIN_ID')!='86' or
        os.getenv('ROS_LOCALHOST_ONLY')!='1' or os.getenv('ROS_DISCOVERY_SERVER')):
        raise RuntimeError('invalid recording boundary')
    manifest=json.loads((folder/'manifest.json').read_text())
    if manifest['bag']!=str(RAW/'rosbag2_2026_09_01-16_38_58'):
        raise RuntimeError('unexpected input')
    # Only this launch process imports the tap. Retain output references until step
    # returns. No writes to any observed array, model, kernel, parameter or packet.
    original_quality=native.quality
    original_context=native.context
    original_pipeline=gpu.Pipeline
    kept={}
    n=0

    def quality(cp,z,v):
        result=original_quality(cp,z,v)
        kept['ground']=result[0]
        if n in (198,199):
            kept.update(elevation=z,variance=v,observed=result[1])
        return result

    def context(cp,numpy,kernels,z,obs,reject,wall):
        result=original_context(cp,numpy,kernels,z,obs,reject,wall)
        if n in (198,199):
            kept.update(input=result[0],valid=result[1],direct=obs,rejected=reject,wall=wall)
        return result

    class Recorder(original_pipeline):
        def step(self,ns,points,base,lidar=None,*,origins=None):
            nonlocal n
            n+=1
            if self.simulation or self.terrain_profile!='flat' or self.variance_profile!='t119':
                raise RuntimeError('unexpected diagnostic configuration')
            packet,world,metrics=super().step(ns,points,base,lidar,origins=origins)
            data={k:v.get() for k,v in kept.items()}
            kept.clear()
            anchor=np.rint(packet['xy'][:2]/.04).astype(int)
            bins=self.mapper.last_bins.get()
            if len(world)!=len(bins) or int(bins[:,2].sum())!=metrics['in_map']:
                raise RuntimeError('wrong native bin receipt')
            # world follows the CUDA input after finite and self-volume filtering.
            # The remaining two flags distinguish valid and actual in-window hits.
            data.update(ns=np.int64(ns),anchor=anchor,base=base,lidar=lidar,bins=bins,world=world)
            with (folder/'detail'/f'{n:04}.npz').open('xb') as out:
                np.savez(out,**data)
            return packet,world,metrics

    native.quality=quality
    native.context=context
    gpu.Pipeline=Recorder
    try:
        node.main()
    finally:
        gpu.Pipeline=original_pipeline
        native.quality=original_quality
        native.context=original_context


if __name__=='__main__':
    main()
