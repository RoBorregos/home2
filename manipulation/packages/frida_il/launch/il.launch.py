"""Arm driver, demo recorder and panel on the robot, without the pick pipeline (./run.sh manipulation --il)."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package: str, name: str, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), "launch", name])
        ),
        launch_arguments=arguments.items(),
    )


def generate_launch_description():
    return LaunchDescription(
        [
            # First: the arm launch sets the log level to WARN for everything after it
            include("frida_il", "demo_recorder.launch.py"),
            include("arm_pkg", "frida_moveit_config.launch.py", show_rviz="false"),
        ]
    )
