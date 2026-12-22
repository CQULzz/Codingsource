"""Optional local Garage simulation. The external adapter owns all motion."""
from scout_bringup.garage import garage


def generate_launch_description():
    return garage()
