#!/usr/bin/env python3
"""Harness nodes for one scenario: referee, recorder and the task's stand-ins."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


# Nodes that replace the robot's vision and speech in each task
STAND_INS = {
    "ppc": ("gt_object_detector.py", "fake_hri.py"),
    "hric": ("hric_director.py",),
}


def launch_setup(context):
    params = [
        {
            "scenario_file": LaunchConfiguration("scenario_file"),
            "run_dir": LaunchConfiguration("run_dir"),
            "llm": LaunchConfiguration("llm"),
            "interruption": LaunchConfiguration("interruption"),
        }
    ]
    task = LaunchConfiguration("task").perform(context)
    return [
        Node(
            package="frida_task_sim",
            executable=script,
            output="screen",
            parameters=params,
            on_exit=Shutdown(),
        )
        for script in (*STAND_INS[task], "referee.py", "recorder.py")
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("scenario_file"),
            DeclareLaunchArgument("run_dir"),
            DeclareLaunchArgument("task", default_value="ppc"),
            DeclareLaunchArgument("llm", default_value="real"),
            DeclareLaunchArgument("interruption", default_value="natural"),
            SetParameter(name="use_sim_time", value=True),
            OpaqueFunction(function=launch_setup),
        ]
    )
