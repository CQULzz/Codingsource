from setuptools import find_packages, setup

setup(
    name="elevation_mapping_cupy",
    version="2.0.0",
    packages=find_packages(where="script"),
    package_dir={"": "script"},
)
