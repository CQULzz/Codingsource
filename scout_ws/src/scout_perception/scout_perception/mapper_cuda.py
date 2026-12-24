"""GPU operations for the pinned 293-cell mapper, independent of HT weights."""
from functools import lru_cache
import numpy as np


_SOURCE = r"""
// Only complete warps participate. One bit per potential event, then a
// prefix sum over 32 times fewer values. Both passes preserve original IDs.
extern "C" __global__ void count_events(const int* cells, int n, int sentinel,
                                       unsigned int* masks, int* counts) {
    const int i = blockIdx.x*blockDim.x + threadIdx.x;
    const unsigned mask = __ballot_sync(0xffffffffu, i<n && cells[i]<sentinel);
    if ((i&31) == 0 && i<n) {
        masks[i>>5] = mask;
        counts[i>>5] = __popc(mask);
    }
}

extern "C" __global__ void write_events(const unsigned int* masks, const int* ends,
                                       int groups, long long* ids) {
    const int group = blockIdx.x*blockDim.x + threadIdx.x;
    if (group >= groups) return;
    unsigned mask = masks[group];
    int begin = group ? ends[group-1] : 0;
    while (mask) {
        ids[begin++] = 32LL*group + __ffs(mask)-1;
        mask &= mask-1;
    }
}

// Each 3x3 branch uses the same nonzero coefficient order as CuPy correlate.
// The interior output does not read padding, even at the largest dilation.
// FMA inside a correlation, distinct FP32 products and sums across branches.
extern "C" __global__ void traversability(const float* height, const float* w,
                                          const float* tail, float* out) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= 287*287) return;
    const int center = (i/287+3)*293 + i%287+3;
    float score = 0.f;
    #pragma unroll
    for (int k=0; k<12; ++k) {
        const int d = 1 + k/4;
        float response = 0.f;
        #pragma unroll
        for (int j=0; j<9; ++j) {
            const float weight = w[k*9+j];
            const int offset = d*((j/3-1)*293 + j%3-1);
            if (weight != 0.f)
                response = __fmaf_rn(height[center+offset], weight, response);
        }
        score = __fadd_rn(score, __fmul_rn(fabsf(response), tail[k]));
    }
    out[i] = expf(-score);
}

// Validate every original endpoint/origin pair before any map update. Only
// error flags cross the device boundary. Keep the two failure classes distinct.
extern "C" __global__ void check_scan(const float* points, const float* origins,
        const float* rotation, const float* world, const float* optics,
        const float* center, int n, unsigned int* status) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    unsigned int failure = 0;
    bool different = false;
    #pragma unroll
    for (int k=0; k<3; ++k) {
        const int j = 3*i+k;
        if (!isfinite(points[j]) || !isfinite(origins[j])) failure |= 1;
        if (!(fabsf(world[j]) <= 65536.f && fabsf(optics[j]) <= 65536.f) ||
            points[j] != __fsub_rn(world[j], center[k]) ||
            origins[j] != __fsub_rn(optics[j], center[k])) failure |= 2;
        different |= world[j] != optics[j];
    }
    if (i == 0) for (int k=0; k<9; ++k)
        if (rotation[k] != (k%4 == 0 ? 1.f : 0.f)) failure |= 1;
    if (!different) failure |= 2;
    if (failure) atomicOr(status, failure);
}

// Count all active native bins and validate both coordinates. Positive finite
// doubles have the same ordering as their unsigned integer bit patterns.
// The maximum and integer count are independent of the reduction schedule.
extern "C" __global__ void bin_error(const float* world, const float* bins,
        int n, long long cx, long long cy, unsigned long long* stats) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    const int lane = threadIdx.x;
    __shared__ unsigned int counts[128];
    __shared__ double errors[128];
    bool active = i<n && bins[3*i+2] == 1.f;
    double err = 0.;
    if (active) {
        const int cell = (int)bins[3*i];
        double dx = (double)world[3*i] - (double)(cx+(cell/293-146))*.04;
        double dy = (double)world[3*i+1] - (double)(cy+(cell%293-146))*.04;
        err = (isfinite(dx) && isfinite(dy)) ? fmax(fabs(dx),fabs(dy)) : 1.e30;
    }
    counts[lane] = active;
    errors[lane] = err;
    __syncthreads();
    for (int width=64; width; width>>=1) {
        if (lane < width) {
            counts[lane] += counts[lane+width];
            errors[lane] = fmax(errors[lane],errors[lane+width]);
        }
        __syncthreads();
    }
    if (lane == 0) {
        atomicAdd(stats, (unsigned long long)counts[0]);
        atomicMax(stats+1, (unsigned long long)__double_as_longlong(errors[0]));
    }
}

// A raw return can veto an otherwise plausible flat-floor posterior. Count
// hits (including duplicates) separately from the set of conflicted cells.
extern "C" __global__ void flag_conflicts(const int* xy, const bool* conflict,
        int n, int cx, int cy, unsigned int* cell, unsigned int* counts) {
    const int i = blockIdx.x*blockDim.x + threadIdx.x;
    if (i >= n || !conflict[i]) return;
    const int r = 145-(xy[2*i]-cx), c = 145-(xy[2*i+1]-cy);
    if ((unsigned)r < 291 && (unsigned)c < 291) {
        atomicOr(cell+r*291+c, 1u);
        atomicAdd(counts, 1u);
    }
}

// Exactly one thread per cell, after all original per-hit tests have run.
// Observation timestamps, variance decay and the elapsed tick count are FP64.
extern "C" __global__ void flat_cells(const float* z, const float* variance,
        const float* dz, const double* stamps, const float* candidates,
        const unsigned int* hit, double now, double tick, double noise,
        bool* observed, bool* rejected, bool* hard, bool* expired, bool* above,
        bool* obstacle, double* age, unsigned int* counts) {
    const int i = blockIdx.x*blockDim.x + threadIdx.x;
    if (i >= 291*291) return;
    const int r = i/291, c = i%291;
    const int j = (291-r)*293 + 291-c;
    const float delta = dz[i], v = variance[i];
    const double t = stamps[j];
    const double elapsed = isnan(t) ? t : fmax(now-t, 0.);
    const double decay = floor((elapsed*1.e9+1.)/tick)*noise;
    const bool valid = isfinite(z[i]);
    const bool raw = hit[i] || (valid && (delta < -.04f || (delta > .04f && delta < .885f)));
    const bool old = rejected[i] && v > .25f && fabsf(delta) <= .04f && !raw &&
                     isfinite(t) && elapsed > 0. && !(candidates[j] > 0.f) &&
                     (double)v-decay <= .25;
    const bool over = valid && delta >= .885f;
    const bool veto = raw || (rejected[i] && !old) || over;
    observed[i] &= !over;
    rejected[i] |= over;
    hard[i] = raw;
    expired[i] = old;
    above[i] = over;
    obstacle[i] = veto;
    age[i] = elapsed;
    if (r >= 25 && r < 266 && c >= 25 && c < 266 && old) atomicAdd(counts+1, 1u);
    if (r >= 132 && r < 159 && c >= 132 && c < 159) {
        if (old) atomicAdd(counts+2, 1u);
        if (raw) atomicAdd(counts+3, 1u);
        if (veto) atomicAdd(counts+4, 1u);
        if (over) atomicAdd(counts+5, 1u);
    }
}
"""


@lru_cache(maxsize=1)
def _module(cp):
    return cp.RawModule(code=_SOURCE, options=('--std=c++11', '--fmad=false'))


def make_filter(cp, weights):
    """Prepare all twelve checked auxiliary filters once, on the mapper device."""
    kernel = _module(cp).get_function('traversability')
    coeff = cp.asarray(np.concatenate(weights[:3], axis=0), dtype=cp.float32, order='C')
    tail = cp.asarray(weights[3], dtype=cp.float32, order='C')
    if coeff.shape != (12, 1, 3, 3) or tail.shape != (1, 12, 1, 1):
        raise ValueError('unexpected mapper filter dimensions')

    def apply(image):
        if image.dtype != cp.float32 or image.shape != (293, 293) or not image.flags.c_contiguous:
            raise ValueError('expected a contiguous native FP32 height map')
        out = cp.empty((1, 1, 287, 287), dtype=cp.float32)
        kernel(((out.size+127)//128,), (128,), (image, coeff, tail, out))
        return out

    return apply


def validate_scan(cp, points, origins, rotation, world, optics, center):
    if (points.ndim != 2 or not 0 < len(points) <= 48845 or
            any(a.shape != (len(points), 3) or a.dtype != cp.float32
                for a in (points, origins, world, optics)) or
            any(not a.flags.c_contiguous for a in (origins, world, optics)) or
            rotation.shape != (3, 3) or rotation.dtype != cp.float32 or
            center.shape != (3,) or center.dtype != cp.float32):
        raise ValueError('expected one registered FP32 endpoint and origin per hit')
    status = cp.zeros(1, dtype=cp.uint32)
    n = len(points)
    kernel = _module(cp).get_function('check_scan')
    kernel(((n+127)//128,), (128,), (cp.ascontiguousarray(points), origins,
            cp.ascontiguousarray(rotation), world, optics, cp.ascontiguousarray(center),
            np.int32(n), status))
    result = int(status.item())
    if result & 1:
        raise ValueError('P106 registered local XYZ and per-hit origins required')
    if result & 2:
        raise ValueError('world registration or origin order')


def bin_error(cp, world, bins, anchor):
    n = world.shape[0] if world.ndim == 2 else 0
    if (world.shape != (n, 3) or bins.shape != world.shape or not 0 < n <= (2**31-1)//3
            or world.dtype != cp.float32 or bins.dtype != cp.float32):
        raise ValueError('expected one native metadata row per registered hit')
    stats = cp.zeros(2, dtype=cp.uint64)
    kernel = _module(cp).get_function('bin_error')
    kernel(((n+127)//128,), (128,), (cp.ascontiguousarray(world), cp.ascontiguousarray(bins),
            np.int32(n), np.int64(anchor[0]), np.int64(anchor[1]), stats))
    result = stats.get()
    return int(result[0]), float(result.view(np.float64)[1])


def flat_classify(cp, z, variance, observed, rejected, world, xy, anchor, base_z,
                  stamps, candidates, ns, tick_ns, noise):
    """AEDE only. Update the two quality masks and retain every raw veto."""
    n = world.shape[0] if world.ndim == 2 else 0
    arrays = (z, variance, observed, rejected)
    if (not 0 < n <= 48845 or world.shape != (n, 3) or world.dtype != cp.float32 or
            xy.shape != (n, 2) or xy.dtype != cp.int32 or
            not all(a.shape == (291, 291) for a in arrays) or
            z.dtype != cp.float32 or variance.dtype != cp.float32 or
            observed.dtype != cp.bool_ or rejected.dtype != cp.bool_ or
            stamps.shape != (293, 293) or stamps.dtype != cp.float64 or
            candidates.shape != (293, 293) or candidates.dtype != cp.float32 or
            not all(a.flags.c_contiguous for a in (*arrays, xy, stamps, candidates)) or
            tick_ns <= 0 or len(anchor) != 2 or any(abs(k) > 2**20 for k in anchor)):
        raise ValueError('unexpected AEDE flat map or hit layout')
    # Use the upstream scalar promotion rules before applying FP32 thresholds.
    hit_z = world[:, 2] - base_z
    delta = z - base_z
    if delta.dtype != cp.float32:
        raise ValueError('expected an FP32 elevation delta')
    conflict = (hit_z < -.04) | ((hit_z > .04) & (hit_z < .885))
    mod = _module(cp)
    counts = cp.zeros(6, dtype=cp.uint32)
    hit = cp.zeros(z.shape, dtype=cp.uint32)
    mod.get_function('flag_conflicts')(((n+127)//128,), (128,),
        (xy, cp.ascontiguousarray(conflict), np.int32(n), np.int32(anchor[0]),
         np.int32(anchor[1]), hit, counts))
    hard, expired, above, obstacle = (cp.empty_like(observed) for _ in range(4))
    age = cp.empty(z.shape, dtype=cp.float64)
    mod.get_function('flat_cells')(((z.size+127)//128,), (128,),
        (z, variance, delta, stamps, candidates, hit, np.float64(ns/1.e9),
         np.float64(tick_ns), np.float64(noise), observed, rejected,
         hard, expired, above, obstacle, age, counts))
    return hard, expired, above, obstacle, age, counts.get().tolist()


def active_events(cp, cells, sentinel):
    """Equivalent to flatnonzero(cells < sentinel) in ascending slot order."""
    n = int(cells.size)
    if (cells.ndim != 1 or cells.dtype != cp.int32 or not cells.flags.c_contiguous
            or not 0 < n <= 2**31-1 or not 0 < sentinel <= 2**31-1):
        raise ValueError('invalid visibility event buffer')
    groups = (n+31)//32
    masks = cp.empty(groups, dtype=cp.uint32)
    counts = cp.empty(groups, dtype=cp.int32)
    mod = _module(cp)
    mod.get_function('count_events')(((n+255)//256,), (256,),
        (cells, np.int32(n), np.int32(sentinel), masks, counts))
    ends = cp.cumsum(counts, dtype=cp.int32)
    ids = cp.empty(int(ends[-1]), dtype=cp.int64)
    if ids.size:
        mod.get_function('write_events')(((groups+127)//128,), (128,),
            (masks, ends, np.int32(groups), ids))
    return ids
