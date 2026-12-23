from setuptools import setup
name = 'scout_perception'
setup(name=name,version='0.1.0',packages=[name],package_data={name:['mapper.json']},
      data_files=[('share/ament_index/resource_index/packages',['resource/'+name]),
                  ('share/'+name,['package.xml','LICENSE.elevation_mapping_cupy']),
                  ('share/'+name+'/launch',['launch/perception.launch.py'])],
      maintainer='Scout research team',maintainer_email='scout@localhost.local',
      description='Real bag and AEDE GPU elevation and HT8', license='Proprietary',
      install_requires=['setuptools'],zip_safe=False,
      entry_points={'console_scripts':['perception = scout_perception.node:main']})
