"""Show the XYZ Octagon CAD export in RViz (ROS 2 port of the Onshape ROS 1 launch).

    ros2 launch xyz_octagon_1_line_assembly display.launch.py            # full CAD model
    ros2 launch xyz_octagon_1_line_assembly display.launch.py gui:=false

The joints of the export (winch gears, camera tilt, gripper racks, end caps) can be moved
with the joint_state_publisher GUI. The `root` link of the export is the CAD origin; the
vehicle frame used by the simulator and the vehicle software is base_link = Rz(+90 deg) * CAD
(the dome / tilting-camera end is the bow), published here as root -> base_link.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('xyz_octagon_1_line_assembly'))
    description = (share / 'urdf/xyz_octagon_1_line_assembly.urdf').read_text()
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='joint_state_publisher GUI'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui', condition=IfCondition(gui)),
        Node(package='joint_state_publisher', executable='joint_state_publisher', condition=UnlessCondition(gui)),
        # root (CAD) -> base_link (X forward = CAD -Y, Z up): yaw -90 deg from root to base_link.
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '0', '--y', '0', '--z', '0', '--yaw', '-1.5707963', '--pitch', '0', '--roll', '0',
                        '--frame-id', 'root', '--child-frame-id', 'base_link']),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'root']),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'rviz/display.rviz')]),
    ])
