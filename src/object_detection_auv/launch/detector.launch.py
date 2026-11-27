import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Paths
    pkg_share = get_package_share_directory('object_detection')
    
    # Launch Arguments
    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value=os.path.join(pkg_share, 'weights', 'shape3_from_best4.torchscript'),
        description='Path to the three-shape model'
    )
    
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/front_camera/image_raw',
        description='Camera image topic to subscribe to'
    )
    
    conf_threshold_arg = DeclareLaunchArgument(
        'conf_threshold',
        default_value='0.25',
        description='Confidence threshold for YOLO'
    )
    
    show_window_arg = DeclareLaunchArgument(
        'show_window',
        default_value='true',
        description='Whether to show the OpenCV visualization window'
    )
    colour_method_arg = DeclareLaunchArgument(
        'colour_method', default_value='water_contrast',
        description='water_contrast (calibrated) or hue_ranges'
    )
    colour_model_arg = DeclareLaunchArgument(
        'colour_model', default_value=os.path.join(pkg_share, 'config', 'colour_model.json'),
        description='Calibrated water-relative colour model JSON'
    )

    # Detector Node
    detector_node = Node(
        package='object_detection',
        executable='detector_node',
        name='yolo_detector',
        output='screen',
        parameters=[{
            'model_path': LaunchConfiguration('model_path'),
            'image_topic': LaunchConfiguration('image_topic'),
            'conf_threshold': LaunchConfiguration('conf_threshold'),
            'show_window': LaunchConfiguration('show_window'),
            'colour_method': LaunchConfiguration('colour_method'),
            'colour_model': LaunchConfiguration('colour_model'),
        }]
    )

    return LaunchDescription([
        model_path_arg,
        image_topic_arg,
        conf_threshold_arg,
        show_window_arg,
        colour_method_arg,
        colour_model_arg,
        detector_node
    ])
