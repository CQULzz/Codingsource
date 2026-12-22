"""Keep the project-local CUDA libraries out of unrelated ROS nodes."""
import os
from pathlib import Path

RAW = Path(os.getenv('SCOUT_ASSETS', os.getenv('SCOUT_DATA_ROOT', '/mnt/data/lzz/Scout_project/home/lzz')))
GPU = Path(os.getenv('SCOUT_GPU_ENV', '/mnt/data/lzz/Orin/workspace/build/leader/s02/bv-gpu'))
WEIGHTS = RAW / 'ele_scout_kit_github_20260827/src/ht_traversability_ros2/models/student_best_epoch_weights.pth'
BAG = RAW / 'rosbag2_2026_09_01-16_40_20'


def gpu_env():
    site = GPU / 'env/lib/python3.10/site-packages'
    cuda = Path(os.getenv('CUDA_PATH', '/usr/local/cuda-12.6'))
    libs = [site / 'torch/lib', GPU / 'cudnn8/root/usr/lib/aarch64-linux-gnu',
            GPU / 'native/libcusparse_lt-linux-aarch64-0.6.3.2-archive/lib',
            cuda / 'targets/aarch64-linux/lib', '/usr/lib/aarch64-linux-gnu/nvidia']
    def path(parts, key):
        return ':'.join([str(p) for p in parts if Path(p).is_dir()] +
                        [s for s in os.getenv(key, '').split(':') if s])
    return {'LD_LIBRARY_PATH': path(libs, 'LD_LIBRARY_PATH'),
            'PYTHONPATH': path([site], 'PYTHONPATH'), 'CUDA_PATH': str(cuda),
            'PYTHONDONTWRITEBYTECODE': '1', 'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1',
            'PYTHONUNBUFFERED': '1'}


def resolve_variance_profile(simulation, requested='auto'):
    """Real bag calibration is pinned. AEDE uses the CMU mapper clock by default."""
    if requested == 'auto':
        return 'cmu' if simulation else 't119'
    if requested == 't119' or (requested == 'cmu' and simulation):
        return requested
    raise ValueError('Expected auto or t119, or cmu for simulation only')
