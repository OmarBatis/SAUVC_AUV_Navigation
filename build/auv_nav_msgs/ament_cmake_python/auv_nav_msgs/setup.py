from setuptools import find_packages
from setuptools import setup

setup(
    name='auv_nav_msgs',
    version='3.0.0',
    packages=find_packages(
        include=('auv_nav_msgs', 'auv_nav_msgs.*')),
)
