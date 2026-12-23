"""Two ordered FP32 stencils equivalent to upstream.quality on the native map."""
from functools import lru_cache

# Pass two must see the complete rejection mask from pass one. Keep the original
# row-major accumulation order, the centre sample and the absent NaN border.
_SOURCE = r"""
enum { N = 291 };
__device__ int index_of(int r, int c) {
    return ((unsigned)r < N && (unsigned)c < N) ? r*N+c : -1;
}
__device__ bool valid(float h, float v) {
    return isfinite(h) && v >= 0.f && v <= .25f;
}
extern "C" __global__ void reject(const float *z, const float *v, bool *obs, bool *bad) {
    const int i = blockIdx.x*blockDim.x + threadIdx.x;
    if (i >= N*N) return;
    bool keep = valid(z[i], v[i]);
    if (keep && v[i] >= .005625f) {
        int count = 0;
        float lo = __int_as_float(0x7f800000), hi = -lo;
        bool near = false;
        for (int x=-1; x<=1; ++x) for (int y=-1; y<=1; ++y) {
            int j = index_of(i/N+x, i%N+y);
            if (j < 0 || j == i || !valid(z[j],v[j])) continue;
            ++count;
            near |= fabsf(z[j]-z[i]) < .12f;
            lo = fminf(lo,z[j]);
            hi = fmaxf(hi,z[j]);
        }
        keep = !(count >= 6 && !near && hi-lo <= .04f);
    }
    obs[i] = keep;
    bad[i] = isfinite(z[i]) && !keep;
}

extern "C" __global__ void smooth(const float *z, const float *v, const bool *obs, float *out) {
    const int i = blockIdx.x*blockDim.x + threadIdx.x;
    if (i >= N*N) return;
    if (!obs[i]) { out[i] = __int_as_float(0x7fc00000); return; }
    const float h = z[i];
    out[i] = h;
    int count = 0;
    float num = 0.f, den = 0.f;
    for (int x=-1; x<=1; ++x) for (int y=-1; y<=1; ++y) {
        int j = index_of(i/N+x, i%N+y);
        if (j < 0 || !obs[j]) continue;
        float diff = z[j]-h, ad = fabsf(diff);
        if (ad >= .075f) return;
        int k = index_of(i/N-x, i%N-y);
        if (k < 0 || !obs[k]) continue;
        if (ad <= .005f && fabsf(z[k]-h) >= .015f) return;
        ++count;
        const float space = (float)(-0.5*((x*.04)*(x*.04)+(y*.04)*(y*.04))/(.045*.045));
        // CuPy diff**2 uses powf, which rounds differently from diff*diff.
        float w = expf(space - .5f*powf(diff,2.f)/.0004f);
        num += w*z[j];
        den += w;
    }
    if (count >= 5) {
        float adj = fmaxf(-.020f,fminf(.020f,num/den-h));
        float blend = fmaxf(0.f,fminf(1.f,(sqrtf(v[i])-.005f)/.020f));
        out[i] = h+adj*blend;
    }
}
"""

@lru_cache(maxsize=1)
def _kernels(cp):
    module = cp.RawModule(code=_SOURCE, options=('--std=c++11', '--fmad=false'))
    return module.get_function('reject'), module.get_function('smooth')


def quality(cp, z, variance):
    for a in (z, variance):
        if a.shape != (291, 291) or a.dtype != cp.float32 or not a.flags.c_contiguous:
            raise ValueError("Expected native contiguous 291x291 float32 input")
    reject, smooth = _kernels(cp)
    obs = cp.empty(z.shape, cp.bool_)
    bad = cp.empty_like(obs)
    ground = cp.empty_like(z)
    blocks = ((z.size + 255)//256,)
    reject(blocks, (256,), (z, variance, obs, bad))
    smooth(blocks, (256,), (z, variance, obs, ground))
    return ground, obs, bad
