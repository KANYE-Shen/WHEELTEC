from setuptools import setup

name = 'wheeltec_explore'
setup(name=name, version='0.1.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/'+name]),
                  ('share/'+name, ['package.xml'])],
      install_requires=['setuptools'], tests_require=['pytest'],
      entry_points={'console_scripts': ['explorer_node = wheeltec_explore.explorer_node:main',
                                       'traffic_map = wheeltec_explore.explorer_node:traffic_main']})
