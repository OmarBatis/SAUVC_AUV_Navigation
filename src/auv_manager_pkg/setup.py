from setuptools import find_packages, setup

package_name = 'auv_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='anas',
    maintainer_email='anas@todo.todo',
    description='AUV manager and state machine',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'main_auv_process = auv_manager.main_auv_process:main',
            'main_auv_process_qualifying = auv_manager.main_auv_process_qualifying:main',
            'example_node = auv_manager.example_node:main',
            'main_gate_node = auv_manager.main_gate_node:main',
            'drum_node = auv_manager.drum_node:main',
            'flare_node = auv_manager.flare_node:main',
        ],
    },
)
