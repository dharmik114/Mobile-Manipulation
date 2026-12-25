from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('mobman_detection')
    params = PathJoinSubstitution([pkg, 'config', 'detection_params.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('visualize', default_value='true'),
        Node(package='mobman_detection', executable='cube_detector', name='cube_detector',
             output='screen', parameters=[params, {'use_sim_time': True}]),
        Node(package='mobman_detection', executable='detection_visualizer', name='detection_visualizer',
             output='screen', condition=IfCondition(LaunchConfiguration('visualize')),
             parameters=[{'use_sim_time': True}]),
    ])
