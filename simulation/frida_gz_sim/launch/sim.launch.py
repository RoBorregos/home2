#!/usr/bin/env python3
"""Gazebo world + FRIDA + ros2_control + sensor bridge."""

import os
import re
import tempfile

import launch.logging
import yaml
from ament_index_python.packages import get_package_share_directory
from frida_gz_sim import door as door_model
from frida_gz_sim.description import build_robot_description
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RENDER_TIMEOUT = 180  # s to wait for the first camera frame, like the spawners' controller-manager timeout


def _door_models(width: float, side: str) -> str:
    """A model directory holding office_door for this leaf, looked up before the package's models."""
    root = tempfile.mkdtemp(prefix="frida_door_")
    os.makedirs(os.path.join(root, "office_door"))
    for name, text in (
        ("model.sdf", door_model.model_sdf(width, side)),
        ("model.config", door_model.model_config()),
    ):
        with open(os.path.join(root, "office_door", name), "w") as f:
            f.write(text)
    return root


def _resource_path(doors: str) -> str:
    """Model and mesh lookup path for gz (the generated door, package models plus every package share)."""
    paths = [
        doors,
        os.path.join(get_package_share_directory("frida_gz_sim"), "models"),
        os.path.expanduser("~/.gz/sim_models"),
    ]
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        share = os.path.join(prefix, "share")
        if os.path.isdir(share):
            paths.append(share)
    extra = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    if extra:
        paths.append(extra)
    return os.pathsep.join(paths)


def _nav_bridge(share: str, odom_drift: bool) -> str:
    """Mobile-base bridge config; with odom drift the true odometry goes to odom_drift.py."""
    path = os.path.join(share, "config", "bridge_nav.yaml")
    if not odom_drift:
        return path
    with open(path) as f:
        topics = yaml.safe_load(f)
    topics = [t for t in topics if t["gz_topic_name"] != "/sim/odom_tf"]
    for topic in topics:
        if topic["ros_topic_name"] == "/odom":
            topic["ros_topic_name"] = "/sim/odom_true"
    out = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
    yaml.safe_dump(topics, out)
    out.close()
    return out.name


def _world_file(world: str, rtf: float) -> tuple[str, str]:
    """The world file (a temp copy at another real-time factor, 0 = as fast as the CPU allows) and its world name."""
    with open(world) as f:
        text = f.read()
    name = re.search(r'<world name="([^"]+)"', text).group(1)
    if rtf != 1.0:
        out = tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False)
        out.write(
            re.sub(
                r"<real_time_factor>[^<]*</real_time_factor>",
                f"<real_time_factor>{rtf}</real_time_factor>",
                text,
            )
        )
        out.close()
        world = out.name
    return world, name


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory("frida_gz_sim")
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    world = LaunchConfiguration("world").perform(context)
    if not os.path.isabs(world):
        world = os.path.join(share, "worlds", world)
    world, world_name = _world_file(
        world, float(LaunchConfiguration("rtf").perform(context))
    )
    width = int(LaunchConfiguration("image_width").perform(context))
    height = int(LaunchConfiguration("image_height").perform(context))
    rate = int(LaunchConfiguration("camera_rate").perform(context))
    grasp_assist = (
        LaunchConfiguration("grasp_assist").perform(context).lower() == "true"
    )
    mobile_base = LaunchConfiguration("mobile_base").perform(context).lower() == "true"
    spawn_x = LaunchConfiguration("spawn_x").perform(context)
    spawn_y = LaunchConfiguration("spawn_y").perform(context)
    spawn_yaw = LaunchConfiguration("spawn_yaw").perform(context)
    spawn_z = LaunchConfiguration("spawn_z").perform(context)
    lidar_rate = int(LaunchConfiguration("lidar_rate").perform(context))
    objects_file = LaunchConfiguration("objects_file").perform(context)
    grasp_max_gap = float(LaunchConfiguration("grasp_max_gap").perform(context))
    door = LaunchConfiguration("door").perform(context).lower() == "true"
    odom_drift = LaunchConfiguration("odom_drift").perform(context).lower() == "true"
    door_width = float(LaunchConfiguration("door_width").perform(context))
    door_side = LaunchConfiguration("door_hinge_side").perform(context)
    doors = _door_models(door_width, door_side)

    robot_description = build_robot_description(
        image_width=width,
        image_height=height,
        camera_rate=rate,
        mobile_base=mobile_base,
        lidar_rate=lidar_rate,
    )
    sim_time = {"use_sim_time": True}
    # RL episodes: the base watchdog and the cloud throttle run on sim time as well
    rl = {
        "sim_time_only": LaunchConfiguration("sim_time_only").perform(context).lower()
        == "true"
    }

    env = {"GZ_SIM_RESOURCE_PATH": _resource_path(doors)}
    gazebo = ExecuteProcess(
        cmd=["gz", "sim", "-s", "--headless-rendering", "-r", "-v", "3", world],
        output="screen",
        additional_env=env,
    )
    # The window runs apart from the server: started together they hang on some hybrid-GPU laptops
    gazebo_gui = [
        ExecuteProcess(
            cmd=["gz", "sim", "-g", "-v", "3"], output="screen", additional_env=env
        )
    ]

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}, sim_time],
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "frida",
            "-x",
            spawn_x,
            "-y",
            spawn_y,
            "-z",
            spawn_z,
            "-Y",
            spawn_yaw,
        ],
    )

    bridge_configs = [os.path.join(share, "config", "bridge.yaml")]
    if mobile_base:
        bridge_configs.append(_nav_bridge(share, odom_drift))

    bridges = [
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name=f"gz_bridge_{index}",
            output="screen",
            parameters=[{"config_file": config}, sim_time],
        )
        for index, config in enumerate(bridge_configs)
    ]

    clock_relay = Node(
        package="frida_gz_sim", executable="clock_relay.py", output="screen"
    )

    cmd_vel_relay = Node(
        package="frida_gz_sim",
        executable="cmd_vel_relay.py",
        output="screen",
        parameters=[sim_time, rl],
    )

    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=[
                name,
                "--controller-manager",
                "/controller_manager",
                "--controller-manager-timeout",
                "180",
            ],
            parameters=[sim_time],
        )

    # gz stops stepping while it sets up rendering for the robot's camera, which ate the
    # spawners' 5 s switch timeout: start them once the camera has rendered a frame
    rendered = ExecuteProcess(
        cmd=["timeout", f"{RENDER_TIMEOUT}"]
        + ["gz", "topic", "-e", "-n", "1", "-t", "/zed_rgbd/camera_info"],
        output="log",
    )

    def start_controllers(event, _context):
        # Never rendered: say so, and start them anyway in case they still come up
        if event.returncode != 0:
            launch.logging.get_logger("sim.launch").error(
                f"no /zed_rgbd/camera_info after {RENDER_TIMEOUT} s: the camera is not rendering"
            )
        return [
            spawner("joint_state_broadcaster"),
            spawner("xarm6_traj_controller"),
            spawner("xarm_gripper_traj_controller"),
        ]

    controllers = RegisterEventHandler(
        OnProcessExit(target_action=rendered, on_exit=start_controllers)
    )

    cloud_fix = Node(
        package="frida_gz_sim",
        executable="cloud_frame_fix.py",
        output="screen",
        parameters=[sim_time, rl],
    )

    xarm_bridge = Node(
        package="frida_gz_sim",
        executable="xarm_sim_bridge.py",
        output="screen",
        parameters=[sim_time],
    )

    joint_effort = Node(
        package="frida_gz_sim",
        executable="joint_effort_sim.py",
        output="screen",
        parameters=[sim_time],
    )

    episode_reset = Node(
        package="frida_gz_sim",
        executable="episode_reset.py",
        output="screen",
        parameters=[
            sim_time,
            {
                "world": world_name,
                "objects_file": objects_file,
                "mobile_base": mobile_base,
                # The door goes back shut and latched with the robot
                "extra_resets": ["/sim/door/reset"] if door else [""],
            },
        ],
    )

    grasp_attach = Node(
        package="frida_gz_sim",
        executable="grasp_attach.py",
        output="screen",
        parameters=[sim_time, {"objects_file": objects_file, "max_gap": grasp_max_gap}],
    )

    drift = Node(
        package="frida_gz_sim",
        executable="odom_drift.py",
        output="screen",
        parameters=[sim_time],
    )

    door_sim = Node(
        package="frida_gz_sim",
        executable="door_sim.py",
        output="screen",
        parameters=[
            sim_time,
            {
                "world": world_name,
                "width": door_width,
                "hinge_side": door_side,
            },
        ],
    )

    return (
        [
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", _resource_path(doors)),
            gazebo,
            *(gazebo_gui if gui else []),
            robot_state_publisher,
            spawn,
            rendered,
        ]
        + bridges
        + [
            clock_relay,
            controllers,
            joint_effort,
            cloud_fix,
            xarm_bridge,
            episode_reset,
        ]
        + ([grasp_attach] if grasp_assist else [])
        + ([cmd_vel_relay] if mobile_base else [])
        + ([door_sim] if door else [])
        + ([drift] if mobile_base and odom_drift else [])
    )


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="false"),
            # Physics real-time factor: above 1 runs faster than real time, 0 as fast as the CPU allows
            DeclareLaunchArgument("rtf", default_value="1.0"),
            # RL episodes: every sim node and the pick pipeline time on sim time only (pass it to sim_manipulation too)
            DeclareLaunchArgument("sim_time_only", default_value="false"),
            DeclareLaunchArgument("world", default_value="pnp_table.sdf"),
            DeclareLaunchArgument("image_width", default_value="640"),
            DeclareLaunchArgument("image_height", default_value="360"),
            DeclareLaunchArgument("camera_rate", default_value="10"),
            # Weld grasped objects to the gripper (physics-only pinches slip in Gazebo)
            DeclareLaunchArgument("grasp_assist", default_value="true"),
            # Mobile base: gz drives base_link from /cmd_vel and both lidars publish
            DeclareLaunchArgument("mobile_base", default_value="false"),
            DeclareLaunchArgument("spawn_x", default_value="0.0"),
            DeclareLaunchArgument("spawn_y", default_value="0.0"),
            DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
            # The chassis collision dips 12 mm below base_link; lift it clear of the floor
            DeclareLaunchArgument("spawn_z", default_value="0.0"),
            DeclareLaunchArgument("lidar_rate", default_value="10"),
            # Latch, lever grip and ground truth for the office_door model
            DeclareLaunchArgument("door", default_value="false"),
            # The office_door leaf (m) and its hinge side seen from the robot facing it
            DeclareLaunchArgument("door_width", default_value=str(door_model.WIDTH)),
            DeclareLaunchArgument("door_hinge_side", default_value="right"),
            # Odometry drift between gz and /odom, set at runtime on the odom_drift node
            DeclareLaunchArgument("odom_drift", default_value="false"),
            # Graspable objects of a generated world (JSON); empty = the pnp_table set
            DeclareLaunchArgument("objects_file", default_value=""),
            # Largest finger-to-object gap grasp assist still welds (m)
            DeclareLaunchArgument("grasp_max_gap", default_value="0.035"),
            OpaqueFunction(function=launch_setup),
        ]
    )
