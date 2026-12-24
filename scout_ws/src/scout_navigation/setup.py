from setuptools import Extension, setup

setup(name='scout_navigation', version='0.1.0', packages=['scout_navigation'],
      ext_modules=[Extension('scout_navigation._grid_ops', ['native/grid_ops.cpp'],
                             language='c++', extra_compile_args=['-std=c++17', '-O3'],
                             optional=True)],
      data_files=[
          ('share/ament_index/resource_index/packages', ['resource/scout_navigation']),
          ('share/scout_navigation', ['package.xml', 'README.md'])],
      install_requires=['setuptools', 'numpy'], zip_safe=False,
      maintainer='Scout Research', maintainer_email='maintainer@localhost.local',
      description='Directed XYθ navigation and receding-horizon exploration',
      license='Proprietary', tests_require=['pytest'],
      entry_points={'console_scripts': [
          'planner = scout_navigation.node:main',
          'audit_packet = scout_navigation.audit:main',
      ]})
