from glob import glob
from setuptools import setup, find_packages
name = 'auv_hardware'
setup(name=name, version='4.0.0', packages=find_packages(exclude=['test']),
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                  ('share/' + name, ['package.xml']), ('share/' + name + '/config', glob('config/*.yaml')),
                  ('share/' + name + '/launch', glob('launch/*.launch.py'))],
      install_requires=['setuptools', 'numpy'], license='Apache-2.0', maintainer='AUV Team',
      maintainer_email='maintainer@example.com',
      description='Thruster allocation, STM32 hub bridge, hydrophone driver',
      entry_points={'console_scripts': [
          'thruster_manager=auv_hardware.thruster_manager_node:main',
          'stm32_bridge=auv_hardware.stm32_bridge_node:main',
          'hydrophone_driver=auv_hardware.hydrophone_node:main',
          'claw_servo_driver=auv_hardware.claw_servo_node:main']})
