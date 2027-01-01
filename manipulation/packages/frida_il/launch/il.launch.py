"""Arm driver, demo recorder and panel on the robot, without the pick pipeline (./run.sh manipulation --il [--xbox], where teleop.sh runs the Xbox node)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package: str, name: str, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), "launch", name])
        ),
        launch_arguments=arguments.items(),
    )


def generate_launch_description():
    xbox = LaunchConfiguration("xbox")
    return LaunchDescription(
        [
            DeclareLaunchArgument("xbox", default_value="false"),
            # First: the arm launch sets the log level to WARN for everything after it
            include("frida_il", "demo_recorder.launch.py", xbox=xbox, realsense=xbox),
            include("arm_pkg", "frida_moveit_config.launch.py", show_rviz="false"),
        ]
    )
