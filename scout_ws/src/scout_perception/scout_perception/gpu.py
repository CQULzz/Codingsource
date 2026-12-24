"""Full-resolution directional inference on the original Scout GPU mapper."""
import os
from pathlib import Path
from time import perf_counter
import numpy as np
import cupy as cp
import torch
from . import upstream as native
from .runtime import mapper_weights, resolve_variance_profile


class Pipeline:
    def __init__(self, assets, weights, *, simulation=False, variance_profile="auto", terrain_profile="flat",
                 compute_profile=None):
        profile = os.environ.get("SCOUT_PERCEPTION_PROFILE", "optimized") if compute_profile is None else compute_profile
        if profile not in ("reference", "optimized"):
            raise ValueError("SCOUT_PERCEPTION_PROFILE must be reference or optimized")
        self.optimized = profile == "optimized"
        from . import quality_cuda
        self.quality = quality_cuda.quality if self.optimized else native.quality
        if terrain_profile not in ("flat","local_plane") or (not simulation and terrain_profile != "flat"):
            raise ValueError("local_plane is an explicit simulation-only terrain profile")
        self.terrain_profile = terrain_profile
        variance_profile = resolve_variance_profile(simulation, variance_profile)
        if not torch.cuda.is_available() or cp.cuda.runtime.getDeviceCount() < 1:
            raise RuntimeError("Both CuPy and NVIDIA PyTorch require a CUDA device")
        self.device = torch.device('cuda:0')
        torch.cuda.set_device(self.device)
        cp.cuda.Device(0).use()
        torch.backends.cudnn.allow_tf32 = False
        torch.backends.cuda.matmul.allow_tf32 = False
        source = native.sources119(Path(assets).resolve())
        aux = mapper_weights(assets)
        self.mapper = native.make_mapper(source, Path(__file__).with_name('mapper.json').read_bytes(),
                                         aux.read_bytes(), cp, np, optimized=self.optimized)
        self.simulation = simulation
        self.variance_profile = variance_profile
        self.variance_tick_ns = 100000000
        if variance_profile == 'cmu':
            # Both specified mapper core and HT_Explo_cmu trial_core use these
            # values. Do not carry the mapper Python class defaults into this arm.
            import yaml
            cmu_cfg = Path(assets) / native.BASE / '../../config/core/core_param.yaml'
            config = yaml.safe_load(cmu_cfg.read_text())
            if (config['time_variance'],config['update_variance_fps']) != (.0001,5.):
                raise ValueError('Changed CMU variance calibration')
            self.mapper.param.time_variance = float(config['time_variance'])
            self.variance_tick_ns = round(1e9/config['update_variance_fps'])
        if simulation:
            # T121 extends the same project's fusion kernel for absolute endpoint/origin pairs.
            from .fusion121 import DeterministicFusion
            self.mapper.deterministic_fusion = DeterministicFusion(
                self.mapper.param, direct_initialization=terrain_profile=='local_plane',
                optimized=self.optimized)
        elif self.optimized:
            from .fusion121 import DeterministicFusion
            self.mapper.deterministic_fusion = DeterministicFusion(
                self.mapper.param, optimized=True,
                recorded_kernels=self.mapper.deterministic_fusion.kernels)
        self.kernels = native.context_module(cp, source)
        self.model = native.student119(torch, source, Path(weights).read_bytes(), self.device)
        self.last = -1
        self.variance_elapsed_ns = 0
        self.map_elapsed_ns = 0
        self.info = dict(compute_profile=profile, device=torch.cuda.get_device_name(), cupy=cp.__version__, torch=torch.__version__,
                         torch_cuda=torch.version.cuda, runtime=cp.cuda.runtime.runtimeGetVersion(),
                         driver=cp.cuda.runtime.driverGetVersion(), weight_sha256=native.WEIGHT,
                         mapper_profile=native.PROFILE, model_sha256=native.MODEL,
                         terrain_profile=terrain_profile, variance_profile=variance_profile,
                         empty_cell_initialization=('first_valid_batch' if terrain_profile=='local_plane'
                                                    else 'legacy'),
                         variance_tick_ns=self.variance_tick_ns,
                         variance_per_tick=self.mapper.param.time_variance)

    def bind_replay_worker(self):
        """Transfer an unused bag pipeline to the single replay worker."""
        if self.simulation or self.last >= 0:
            raise RuntimeError('Expected a fresh read-only replay pipeline')
        torch.cuda.set_device(self.device)
        cp.cuda.Device(0).use()
        # Finish construction on the creating thread's streams before use.
        torch.cuda.synchronize(self.device)

    def step(self, ns, points, base, lidar=None, *, origins=None):
        start = perf_counter()
        if ns <= self.last:
            raise ValueError('Out-of-order point cloud')
        m = self.mapper
        a,b,c = (cp.cuda.Event() for _ in range(3))
        a.record()
        cloud = cp.asarray(points, dtype=cp.float32)
        if self.simulation:
            if origins is None or lidar is not None:
                raise ValueError('Registered simulator scan needs per-hit origins')
            world = cp.ascontiguousarray(cloud)
            optics = cp.ascontiguousarray(cp.asarray(origins,dtype=cp.float32))
        else:
            cloud = cloud[cp.isfinite(cloud).all(axis=1)]
            # Only exclude the Scout body volume. Do not create support beneath it.
            rel = np.linalg.inv(base) @ lidar
            body = cloud @ cp.asarray(rel[:3,:3].T,dtype=cp.float32) + cp.asarray(rel[:3,3],dtype=cp.float32)
            cloud = cloud[~((abs(body[:,0]) < .52) & (abs(body[:,1]) < .41) &
                             (body[:,2] > -.08) & (body[:,2] < 1.05))]
            if len(cloud) == 0:
                raise ValueError('No finite non-body LiDAR returns')
            rotation = cp.asarray(np.ascontiguousarray(lidar[:3,:3]), dtype=cp.float32)
            translation = cp.asarray(lidar[:3,3], dtype=cp.float32)
            world = cloud @ rotation.T + translation
        anchor = tuple(map(int,np.floor(base[:2,3]/.04+.5)))
        target = cp.asarray((anchor[0]*.04,anchor[1]*.04,base[2,3]),dtype=cp.float64)
        m.move_to(target, cp.asarray(base[:3,:3]))
        m.center[:2]=target[:2].astype(cp.float32)
        if self.last >= 0:
            # Simulation variance follows its selected sensor-time calibration,
            # independent of wall time, controller callbacks and acknowledgements.
            if self.simulation:
                self.map_elapsed_ns += ns-self.last
                self.variance_elapsed_ns += ns-self.last
                interval_ns = round(m.param.time_interval*1e9)
                n, self.map_elapsed_ns = divmod(self.map_elapsed_ns, interval_ns)
                for _ in range(n):
                    m.update_time()
                n, self.variance_elapsed_ns = divmod(self.variance_elapsed_ns,self.variance_tick_ns)
                for _ in range(n):
                    m.update_variance()
            else:
                m.update_time()
                m.update_variance()
        if self.simulation:
            m.deterministic_fusion.bind121(world,optics,anchor,m.center)
            incoming = cp.ascontiguousarray(world-m.center)
            rotation, translation = cp.eye(3, dtype=cp.float32), optics
        else:
            incoming = cloud
        if self.optimized:
            # No additional channels. Recorded scans were filtered above and
            # T121 checks all origin pairs. Both inputs are private copies
            # because the mapper replaces XYZ with its bin metadata in place.
            m.update_map_with_kernel(incoming, [], rotation, translation.copy(), 0., 0.,
                                     observation_stamp=ns/1e9)
        else:
            m.input_pointcloud(incoming, ['x','y','z'], rotation, translation.copy(), 0., 0.,
                               observation_stamp=ns/1e9)
        center = m.center.get().astype(float)
        xy = np.rint(center[:2] / .04) * .04
        if (np.max(abs(center[:2] - xy)) > .0001 or
                np.max(abs(xy - base[:2,3])) > .0201):
            raise RuntimeError('Mapper registration drift')
        z = cp.ascontiguousarray(m.get_elevation()[::-1,::-1])
        variance = cp.ascontiguousarray(m.get_variance()[::-1,::-1])
        if not bool(cp.array_equal(cp.isfinite(z), (m.elevation_map[2,1:-1,1:-1]>.5)[::-1,::-1])):
            raise RuntimeError('Reversed grid and native height validity differ')
        # Compare every in-map native point address to its registered world hit.
        if self.optimized:
            from .mapper_cuda import bin_error
            in_map, max_error = bin_error(cp, world, m.last_bins, anchor)
        else:
            active = m.last_bins[:,2]==1
            ids = m.last_bins[active,0].astype(cp.int32)
            bins = cp.stack((ids//293,ids%293),axis=1)-146
            dist = cp.abs(world[active,:2] - (bins+cp.asarray(anchor))*.04)
            max_error = float(cp.max(dist).item()) if dist.size else 0.
            in_map = len(ids)
        if max_error > .0201:
            raise RuntimeError(f'Point-to-cell mismatch: {max_error} m')
        ground, observed, rejected = self.quality(cp,z,variance)
        # Local steps, not absolute ENU altitude. Maintain finite rejects as occupied.
        # Both simulation branches below compute their own hard mask.
        if not self.simulation or not self.optimized:
            from cupyx.scipy.ndimage import minimum_filter
            low = minimum_filter(cp.where(observed,ground,cp.float32(cp.inf)), size=5)
            hard = observed & (ground-low > .18)
        diagnostics = {}
        planes = {}
        if self.terrain_profile == 'local_plane':
            from .local_plane import classify
            observed, obstacle, hard, above, planes, counts = classify(
                z, observed, rejected, world, m.deterministic_fusion.audit121[0], anchor, base)
            # No age-only reinstatement in the experimental mode. An invalid or
            # ambiguous measurement cannot grant direct coverage or an HT score.
            expired = cp.zeros_like(obstacle)
            age = cp.maximum(ns/1e9-m.observation_stamps[0,1:-1,1:-1][::-1,::-1],0.)
            rejected |= obstacle
            diagnostics = self._rejections(base, xy, z, variance, age, expired,
                                            hard, obstacle, above, counts['raw_height_veto_hits'])
            diagnostics.update(counts)
        elif self.simulation and self.optimized:
            from .mapper_cuda import flat_classify
            hard, expired, above, obstacle, age, counts = flat_classify(
                cp, z, variance, observed, rejected, world, m.deterministic_fusion.audit121[0],
                anchor, base[2,3], m.observation_stamps[0], m.new_map[4],
                ns, self.variance_tick_ns, m.param.time_variance)
            diagnostics = self._rejections(base, xy, z, variance, age, expired,
                                            hard, obstacle, above, counts[0], counts=counts)
        elif self.simulation:
            # In AEDE only, the base has fixed floor height. Keep direct obstacle
            # hits even when the elevation posterior rejects/mixes them (T121).
            delta = z - base[2,3]
            hard = cp.isfinite(z) & ((delta < -.04) | ((delta>.04)&(delta<.885)))
            hit_z = world[:,2] - base[2,3]
            conflict = (hit_z < -.04) | ((hit_z > .04) & (hit_z < .885))
            raw_xy = m.deterministic_fusion.audit121[0]
            ij = 145 - (raw_xy - cp.asarray(anchor,dtype=cp.int32))
            in_window = cp.all((ij>=0) & (ij<291),axis=1)
            hit = ij[in_window & conflict]
            hard[hit[:,0],hit[:,1]] = True
            # Confidence decay of previously accepted level floor is missing
            # support, not evidence of an obstacle. Never restore h, scores or
            # coverage from this classification. Non-age rejects remain vetoes.
            stamp = m.observation_stamps[0,1:-1,1:-1][::-1,::-1]
            age = cp.maximum(ns/1e9-stamp,0.)
            # Count only full elapsed variance intervals since that observation.
            aged_variance = cp.floor((age*1e9+1.)/self.variance_tick_ns) * m.param.time_variance
            new_candidates = m.new_map[4,1:-1,1:-1][::-1,::-1] > 0
            expired = (rejected & (variance>.25) & (abs(delta)<=.04) & ~hard &
                       cp.isfinite(stamp) & (age>0.) & ~new_candidates &
                       (variance-aged_variance<=.25))
            above = cp.isfinite(z) & (delta>=.885)
            obstacle = hard | (rejected & ~expired) | above
            observed &= ~above
            rejected |= above
            # Keep insufficient evidence out of the HT context just as in T121.
            diagnostics = self._rejections(base, xy, z, variance, age, expired,
                                            hard, obstacle, above, len(hit))
        else:
            obstacle = hard | rejected
        direct = observed & ~obstacle
        wall = cp.where(obstacle,z,cp.float32(cp.nan))
        tensor, valid = native.context(cp,np,self.kernels,ground,direct,rejected,wall)
        if tensor is None:
            raise RuntimeError('No measured terrain in GPU map')
        b.record()
        with torch.inference_mode():
            x = torch.from_dlpack(tensor)[None,None]
            if x.device != self.device or x.dtype != torch.float32:
                raise RuntimeError('Invalid CUDA input')
            logits = self.model(x)
            if logits.shape != (1,8,2,241,241) or logits.device != self.device:
                raise RuntimeError('Expected eight CUDA class pairs')
            probabilities = torch.softmax(logits,dim=2)[0,:,1].contiguous()
            if not torch.isfinite(probabilities).all().item():
                raise RuntimeError('Non-finite CUDA HT scores')
            scores = cp.from_dlpack(probabilities)
        c.record()
        crop = (slice(25,-25),)*2
        me = direct[crop]
        ob = obstacle[crop]
        h = z[crop]
        if not self.optimized:
            ph = me.copy()
        fresh = (m.new_map[2,26:-26,26:-26][::-1,::-1] > 0) & me
        # Keep network context separate from true measured support.
        packet = dict(ns=np.int64(ns), xy=np.r_[xy,.04], h=h.get(), me=me.get(), ob=ob.get(),
                      ph=None if self.optimized else ph.get(), v=valid.get(), s=scores.get(), hard=hard[crop].get(), fresh=fresh.get(),
                      root_m=np.r_[base[:2,3],np.arctan2(base[1,0],base[0,0])])
        if self.optimized:
            packet['ph'] = packet['me'].copy()
        if self.simulation:
            packet['expired'] = expired[crop].get()
            packet.update({k:v[crop].get() for k,v in planes.items()})
        out_cloud = None if self.simulation else world.get()
        c.synchronize()
        self.last = ns
        ok = packet['v'] & packet['me']
        # Reduce contiguous direction planes before selecting valid cells.
        if self.optimized:
            varying = np.count_nonzero((np.ptp(packet['s'], axis=0) > 1e-5) & ok)
        else:
            varying = (np.ptp(packet['s'][:,ok], axis=0) > 1e-5).sum()
        metrics = dict(ns=ns, points=len(cloud), in_map=in_map, max_axis_error_m=max_error, measured=int(packet['me'].sum()),
                       scored=int(ok.sum()), hard=int(packet['hard'].sum()), fresh=int(packet['fresh'].sum()), obstacles=int(packet['ob'].sum()),
                       varying=int(varying),
                       map_ms=round(cp.cuda.get_elapsed_time(a,b),3),
                       ht_ms=round(cp.cuda.get_elapsed_time(b,c),3),
                       pipeline_ms=round((perf_counter()-start)*1e3,3),
                       torch_peak_bytes=torch.cuda.max_memory_allocated(),
                       torch_reserved_bytes=torch.cuda.memory_reserved(),
                       cupy_pool_bytes=cp.get_default_memory_pool().total_bytes())
        metrics.update(diagnostics)
        return packet, out_cloud, metrics

    @staticmethod
    def _rejections(base, xy, z, variance, age, expired, hard, obstacle, above, hits, *, counts=None):
        # Only a diagnostic. The planner checks the full oriented swept body.
        sl = (slice(132,159),)*2
        if counts is None:
            total = int(expired[25:-25,25:-25].sum())
            near = [int(mask[sl].sum()) for mask in (expired, hard, obstacle, above)]
        else:
            total, near = counts[1], counts[2:]
        close = dict(zip(('expired', 'hard', 'veto', 'overhead'), near))
        if close['expired'] or close['veto']:
            local = cp.argwhere((expired|obstacle)[sl]).get()
            xs = xy[0]+(13-local[:,0])*.04
            ys = xy[1]+(13-local[:,1])*.04
            k = np.argmin((xs-base[0,3])**2+(ys-base[1,3])**2)
            i,j = (local[k]+132).tolist()
            close['expired_cells'] = (np.rint(xy/.04).astype(int)+13-
                                      cp.argwhere(expired[sl]).get()).tolist()
            close['nearest'] = dict(cell=[int(round(xs[k]/.04)),int(round(ys[k]/.04))],
                                    dz_m=float(z[i,j])-float(base[2,3]),
                                    variance=float(variance[i,j]),age_s=float(age[i,j]),
                                    reason=('hard' if bool(hard[i,j]) else
                                            'age_only' if bool(expired[i,j]) else 'quality'))
        return dict(near_base=close, raw_height_veto_hits=int(hits),
                    expired=total)

