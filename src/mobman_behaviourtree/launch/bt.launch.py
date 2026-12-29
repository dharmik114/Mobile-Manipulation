from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("mobman_behaviourtree")
    detection_pkg = FindPackageShare("mobman_detection")
    params = PathJoinSubstitution([pkg, "config", "bt_params.yaml"])
    arm_kinematics = PathJoinSubstitution([pkg, "config", "arm_kinematics.yaml"])
    detection_params = PathJoinSubstitution([detection_pkg, "config", "detection_params.yaml"])
    tree = PathJoinSubstitution([pkg, "trees", "fetch_cube.xml"])
    cubes = LaunchConfiguration("cubes_file")
    visualize = LaunchConfiguration("visualize_detections")
    sim = {"use_sim_time": True}
    return LaunchDescription([
        DeclareLaunchArgument("cubes_file", default_value=PathJoinSubstitution(
            [FindPackageShare("mobman_bringup"), "config", "cubes.yaml"])),
        DeclareLaunchArgument("visualize_detections", default_value="true"),
        Node(package="mobman_detection", executable="cube_detector", name="cube_detector",
             output="screen", parameters=[detection_params, sim]),
        # Optional: set visualize_detections:=false when the camera overlay is not needed.
        Node(package="mobman_detection", executable="detection_visualizer", name="detection_visualizer",
             output="screen", condition=IfCondition(visualize), parameters=[sim]),
        Node(package="mobman_behaviourtree", executable="arm_task_server",
             output="screen", parameters=[params, arm_kinematics, sim]),
        Node(package="mobman_behaviourtree", executable="bt_runner", output="screen",
             parameters=[params, cubes, sim, {"tree_file": tree}]),
    ])
