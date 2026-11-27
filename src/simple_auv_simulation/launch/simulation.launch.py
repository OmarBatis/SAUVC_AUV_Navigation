import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory('auv_planar_sim')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    # Process URDF
    xacro_file = os.path.join(pkg_share, 'urdf', 'auv.urdf.xacro')
    robot_desc = xacro.process_file(xacro_file).toxml()

    # Launch Arguments
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='pool.world',
        description='World file (pool.world or underwater.world)'
    )
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')

    # World file path
    world_path = PathJoinSubstitution([
        pkg_share, 'worlds', LaunchConfiguration('world')
    ])

    # GZ_SIM_RESOURCE_PATH replaces GAZEBO_MODEL_PATH in Gazebo Harmonic
    gz_model_path = os.path.join(pkg_share, 'models')
    if 'GZ_SIM_RESOURCE_PATH' in os.environ:
        gz_model_path += ':' + os.environ['GZ_SIM_RESOURCE_PATH']
    env_action = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', gz_model_path)


    # Gazebo Harmonic launch
    gz_sim = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(
            ros_gz_sim_share,
            'launch',
            'gz_sim.launch.py'
        )
    ),
    launch_arguments={
        'gz_args': [
            '-r -v 4 ',
            world_path,
            ' --render-engine ogre2'
        ]
    }.items()
)
    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc}]
    )

    # Spawn robot via ros_gz_sim (replaces gazebo_ros spawn_entity.py)
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'auv',
            '-topic', 'robot_description',
            '-x', '-12.0', '-y', '0.0', '-z', '-0.5',
        ],
        output='screen'
    )

    # ros_gz_bridge: sensors, odometry, force application
    bridge_config = os.path.join(pkg_share, 'config', 'ros_gz_bridge.yaml')
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen'
    )

    # 6-DOF Controller
    controller = Node(
        package='auv_planar_sim',
        executable='auv_6dof_controller.py',
        name='auv_6dof_controller',
        output='screen',
        parameters=[{'link_name': 'auv::base_link'}]
    )

    # RViz
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'auv.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    # Object Detection Node
    detector_node = Node(
        package='object_detection',
        executable='detector_node',
        name='yolo_detector',
        output='screen',
        parameters=[{
            'show_window': True,
            'conf_threshold': 0.3
        }]
    )

    # AUV Manager Task Nodes
    gate_task_node = Node(
        package='auv_manager',
        executable='main_gate_node',
        name='main_gate_node',
        output='screen'
    )

    drum_task_node = Node(
        package='auv_manager',
        executable='drum_node',
        name='drum_node',
        output='screen'
    )

    flare_task_node = Node(
        package='auv_manager',
        executable='flare_node',
        name='flare_node',
        output='screen'
    )

    import random
    spawn_nodes = []


    # 1. Gate — fixed X, random Y
    gate_y = round(random.uniform(-7.0, 7.0), 2)
    spawn_nodes.append(Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'gate',
            '-file', os.path.join(gz_model_path, 'gate', 'model.sdf'),
            '-x', '4.0', '-y', str(gate_y), '-z', '-1.2',
            '-R', '1.57', '-P', '0', '-Y', '1.57'
        ],
        output='screen'
    ))



    orange_flare_x = round(random.uniform(-8.0, -4.0), 2)
    orange_flare_y = round(random.uniform(-7.0,   7.0), 2)
    spawn_nodes.append(Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'orange_flare',
            '-file', os.path.join(gz_model_path, 'orange_flare', 'model.sdf'),
            '-x', str(orange_flare_x), '-y', str(orange_flare_y), '-z', '-1.37',
            '-R', '1.57', '-P', '0', '-Y', '0'
        ],
        output='screen'
    ))

    for flare_name in ['blue_flare', 'red_flare', 'yellow_flare']:
        fx = round(random.uniform(-4.0, 4.0), 2)
        fy = round(random.uniform(-7.0, 7.0), 2)
        spawn_nodes.append(Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', flare_name,
                '-file', os.path.join(gz_model_path, flare_name, 'model.sdf'),
                '-x', str(fx), '-y', str(fy), '-z', '-1.45',
                '-R', '1.57', '-P', '0', '-Y', '0'
            ],
            output='screen'
        ))

    pail_y_slots = [5.0, 3.0, 0.0, -3.0, -5.0]
    random.shuffle(pail_y_slots)

    spawn_nodes.append(Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'blue_drum',
            '-file', os.path.join(gz_model_path, 'blue_drum', 'model.sdf'),
            '-x', '11.0', '-y', str(pail_y_slots[0]), '-z', '-1.3',
            '-R', '1.57', '-P', '0', '-Y', '0'
        ],
        output='screen'
    ))
    for idx, y in enumerate(pail_y_slots[1:], start=1):
        spawn_nodes.append(Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', f'red_drum_{idx}',
                '-file', os.path.join(gz_model_path, 'red_drum', 'model.sdf'),
                '-x', '11.0', '-y', str(y), '-z', '-1.3',
                '-R', '1.57', '-P', '0', '-Y', '0'
            ],
            output='screen'
        ))

    return LaunchDescription([
        world_arg,
        rviz_arg,
        env_action,
        gz_sim,
        robot_state_publisher,
        spawn_entity,
        bridge,
        controller,
        rviz_node,
        detector_node,
        gate_task_node,
        drum_task_node,
        flare_task_node,
        *spawn_nodes
    ])
