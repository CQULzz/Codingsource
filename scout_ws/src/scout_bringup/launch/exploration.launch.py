"""Run the local AEDE simulator, GPU mapper and feedback-synchronized planner."""
from scout_bringup.launch_system import simulation


def generate_launch_description():
    return simulation("exploration")
