from setuptools import setup
setup(name='tcmax_balance_bridge',version='0.1.0',packages=['tcmax_balance_bridge'],
      data_files=[('share/ament_index/resource_index/packages',['resource/tcmax_balance_bridge']),
                  ('share/tcmax_balance_bridge',['package.xml'])],
      install_requires=['setuptools'],zip_safe=True,maintainer='Project contributors',
      maintainer_email='maintainers@example.com',description='ROS 2 bridge for MuJoCo motorcycle controller testing',
      license='LGPL-3.0-or-later',entry_points={'console_scripts':[
          'sim_node = tcmax_balance_bridge.sim_node:main',
          'controller_node = tcmax_balance_bridge.controller_node:main']})
