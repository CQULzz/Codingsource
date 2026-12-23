"""Launch one Scout task. The default is recorded data with no controller."""
from scout_bringup.scout import scout


def generate_launch_description():
    return scout()
