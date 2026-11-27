from glob import glob
from setuptools import setup
name = 'auv_bringup'
setup(name=name, version='4.0.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                  ('share/' + name, ['package.xml']), ('share/' + name + '/launch', glob('launch/*.launch.py')),
                  ('share/' + name + '/config', glob('config/*.yaml'))],
      install_requires=['setuptools'], license='Apache-2.0', maintainer='AUV Team',
      maintainer_email='maintainer@example.com', description='SAUVC launch entry points')
