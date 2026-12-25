"""ros2 launch mobman_bringup bringup.launch.py
Starts, in order: Gazebo + RViz + controllers (display.launch.py) -> Nav2 -> MoveIt -> behavior tree
stack (arm server, cube detector, runner) -> task manager GUI.
If your PC is slow, increase the delays below."""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def inc(pkg, f, args=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share(pkg), 'launch', f)),
        launch_arguments=(args or {}).items())


def generate_launch_description():
    cubes = os.path.join(share('mobman_bringup'), 'config', 'cubes.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('nav_delay', default_value='8.0'),
        DeclareLaunchArgument('moveit_delay', default_value='10.0'),
        DeclareLaunchArgument('bt_delay', default_value='20.0'),
        DeclareLaunchArgument('gui_delay', default_value='24.0'),
        DeclareLaunchArgument('visualize_detections', default_value='true'),
        inc('mobman_description', 'display.launch.py'),                              # Gazebo + RViz + bridge + controllers
        TimerAction(period=LaunchConfiguration('nav_delay'), actions=[inc('mobman_navigation', 'navigation.launch.py')]),
        TimerAction(period=LaunchConfiguration('moveit_delay'), actions=[inc('mobman_moveit_config', 'move_group.launch.py')]),
        TimerAction(period=LaunchConfiguration('bt_delay'),
                    actions=[inc('mobman_behaviourtree', 'bt.launch.py', {
                        'cubes_file': cubes,
                        'visualize_detections': LaunchConfiguration('visualize_detections')
                    })]),
        TimerAction(period=LaunchConfiguration('gui_delay'),
                    actions=[Node(package='mobman_task_manager', executable='task_manager', output='screen')]),
    ])
