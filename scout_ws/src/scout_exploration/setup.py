from glob import glob
from setuptools import setup

setup(name="scout_exploration", version="0.1.0", packages=["scout_exploration"],
      data_files=[
          ("share/ament_index/resource_index/packages", ["resource/scout_exploration"]),
          ("share/scout_exploration", ["package.xml"] + glob("*.md"))],
      install_requires=["setuptools"], zip_safe=False,
      maintainer="Scout Research", maintainer_email="maintainer@localhost.local",
      description="Scout exploration with verified directed continuations",
      license="Proprietary", tests_require=["pytest"])
