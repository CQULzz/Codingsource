"""Bitwise regression checks for the optimized elevation-quality CUDA kernels.

The test is intentionally skipped on machines without CuPy/CUDA. Real-bag
packet comparisons are covered by compare_profiles.py.
"""
import numpy as np
import pytest

cp = pytest.importorskip("cupy")

from scout_perception import upstream
from scout_perception import quality_cuda


def _assert_same(reference, candidate):
    ref_h, ref_obs, ref_bad = reference
    got_h, got_obs, got_bad = candidate
    ref_obs = cp.asnumpy(ref_obs)
    got_obs = cp.asnumpy(got_obs)
    ref_bad = cp.asnumpy(ref_bad)
    got_bad = cp.asnumpy(got_bad)
    np.testing.assert_array_equal(got_obs, ref_obs)
    np.testing.assert_array_equal(got_bad, ref_bad)

    ref_h = cp.asnumpy(ref_h)
    got_h = cp.asnumpy(got_h)
    np.testing.assert_array_equal(np.isnan(got_h), np.isnan(ref_h))
    finite = np.isfinite(ref_h)
    np.testing.assert_array_equal(
        got_h[finite].view(np.uint32), ref_h[finite].view(np.uint32)
    )


def _cases():
    rng = np.random.default_rng(20261224)

    flat_z = np.full((291, 291), np.float32(1.25))
    flat_v = np.full_like(flat_z, np.float32(0.001))
    yield flat_z, flat_v

    random_z = rng.normal(0.7, 0.15, size=(291, 291)).astype(np.float32)
    random_v = rng.uniform(0.0, 0.25, size=(291, 291)).astype(np.float32)
    yield random_z, random_v

    boundary_z = rng.normal(0.0, 0.2, size=(291, 291)).astype(np.float32)
    boundary_v = rng.uniform(-0.1, 0.35, size=(291, 291)).astype(np.float32)
    boundary_z[0, 0] = np.float32(np.nan)
    boundary_z[0, 1] = np.float32(np.inf)
    boundary_z[1, 0] = np.float32(-np.inf)
    boundary_v[2, 2] = np.float32(np.nan)
    boundary_v[3, 3] = np.float32(-0.0)
    boundary_v[4, 4] = np.float32(0.005625)
    boundary_v[5, 5] = np.float32(0.25)
    yield boundary_z, boundary_v

    isolated_z = np.full((291, 291), np.float32(np.nan))
    isolated_v = np.full_like(isolated_z, np.float32(np.nan))
    for row, col, height, variance in (
        (0, 0, 1.0, 0.0),
        (1, 1, 1.1, 0.005625),
        (145, 145, 2.0, 0.25),
        (145, 146, 2.3, 0.0),
        (289, 289, 0.8, 0.02),
        (290, 290, 0.9, 0.02),
    ):
        isolated_z[row, col] = np.float32(height)
        isolated_v[row, col] = np.float32(variance)
    yield isolated_z, isolated_v


@pytest.mark.parametrize("z,v", list(_cases()))
def test_quality_cuda_matches_reference(z, v):
    z_gpu = cp.asarray(z)
    v_gpu = cp.asarray(v)
    reference = upstream.quality(cp, z_gpu, v_gpu)
    optimized = quality_cuda.quality(cp, z_gpu, v_gpu)
    _assert_same(reference, optimized)


def test_quality_cuda_rejects_non_native_layout():
    z = cp.zeros((291, 291), dtype=cp.float32)
    v = cp.zeros_like(z)
    with pytest.raises(ValueError):
        quality_cuda.quality(cp, z[:, ::2], v[:, ::2])
    with pytest.raises(ValueError):
        quality_cuda.quality(cp, cp.zeros((290, 291), dtype=cp.float32), v)
