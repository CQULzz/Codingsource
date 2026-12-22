from glob import glob
from setuptools import setup

name = "scout_bringup"
setup(
    name=name, version="0.1.0", packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
        ("share/" + name + "/launch", glob("launch/*.launch.py")),
        ("share/" + name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"], zip_safe=False,
    maintainer="Scout research team", maintainer_email="scout@localhost.invalid",
    description="ROS 2 local playback, shared navigation and RViz integration.",
    license="Proprietary",
    entry_points={"console_scripts": ["audit = scout_bringup.audit:main"]},
)
