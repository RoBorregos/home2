"""Demo recorder; teach_mode:=false in sim (no arm to push by hand)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = {
        "teach_mode": "true",
        "use_sim_time": "false",
        "data_dir": "/workspace/src/il_data",
        "joint_topic": "/xarm/joint_states",  # sim: /joint_states
        "rate": "15.0",
        "replay_speed": "1.0",
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
        + [
            Node(
                package="frida_il",
                executable="demo_recorder.py",
                name="demo_recorder",
                output="screen",
                emulate_tty=True,
                parameters=[{k: LaunchConfiguration(k) for k in args}],
            )
        ]
    )
