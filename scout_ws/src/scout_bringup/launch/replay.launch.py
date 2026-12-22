"""Run the genuine bag → GPU → planner chain, with no motion controller."""
from scout_bringup.launch_system import replay


def generate_launch_description():
    return replay()
