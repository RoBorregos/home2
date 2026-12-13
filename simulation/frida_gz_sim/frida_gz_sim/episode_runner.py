"""Runs episode commands on a sim started with --rl, timing them on sim time, and scores them (episodes.py)."""

import os
import re
import signal
import subprocess
import time

import rclpy
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

DEFAULT_COMMAND = [
    "ros2",
    "run",
    "frida_gz_sim",
    "sim_pnp_task_manager.py",
    "--ros-args",
    "-p",
    "use_sim_time:=true",
]
# Wall limit as a multiple of a sim-time limit, for a sim that stops publishing /clock
WALL_BACKSTOP = 10.0


class Runner(Node):
    def __init__(self):
        super().__init__(
            "episode_runner",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )

    def sim_seconds(self) -> float:
        rclpy.spin_once(self, timeout_sec=0.05)
        return self.get_clock().now().nanoseconds / 1e9

    def wait(self, done, seconds: float) -> bool:
        """Spins until done() for up to `seconds` of sim time, with a wall backstop."""
        end = self.sim_seconds() + seconds
        wall_end = time.monotonic() + WALL_BACKSTOP * seconds
        while not done():
            if self.sim_seconds() >= end or time.monotonic() >= wall_end:
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        return True

    def call(self, service_type, name: str, request, timeout: float = 120.0):
        client = self.create_client(service_type, name)
        try:
            if not self.wait(client.service_is_ready, 10.0):
                return None
            future = client.call_async(request)
            return future.result() if self.wait(future.done, timeout) else None
        finally:
            self.destroy_client(client)

    def trigger(self, name: str):
        return self.call(Trigger, name, Trigger.Request())

    def set_params(self, node: str, values: dict) -> bool:
        request = SetParameters.Request(
            parameters=[
                Parameter(k, value=v).to_parameter_msg() for k, v in values.items()
            ]
        )
        result = self.call(SetParameters, f"{node}/set_parameters", request, 10.0)
        return result is not None and all(r.successful for r in result.results)

    def sim_time_only(self) -> bool:
        """True when both launches got --rl: sim.launch (cloud_frame_fix) and sim_manipulation (xArm emulator)."""
        # Sim time starts with the first /clock; limits taken before it would expire at once
        deadline = time.monotonic() + 30.0
        while self.sim_seconds() == 0.0 and time.monotonic() < deadline:
            pass
        request = GetParameters.Request(names=["sim_time_only"])
        for node in ("/cloud_frame_fix", "/xarm_velocity_sim"):
            result = self.call(GetParameters, f"{node}/get_parameters", request, 10.0)
            if not (result and result.values and result.values[0].bool_value):
                self.get_logger().error(f"{node} is not on sim_time_only")
                return False
        return True

    def reset_episode(self):
        """Trigger reply of /sim/episode/reset; the first call saves the scene instead."""
        reply = self.trigger("/sim/episode/reset")
        if reply is not None and reply.message.startswith("nothing saved"):
            reply = self.trigger("/sim/episode/save")
        return reply


def run_episode(runner: Runner, command: list[str], log: str, timeout: float):
    """Runs the command for up to `timeout` sim seconds; returns (RESULT text, sim s, wall s)."""
    start_sim, start_wall = runner.sim_seconds(), time.monotonic()
    with open(log, "w") as out:
        process = subprocess.Popen(
            command, stdout=out, stderr=subprocess.STDOUT, start_new_session=True
        )
        finished = False
        try:
            finished = runner.wait(lambda: process.poll() is not None, timeout)
        finally:
            # Timeout or Ctrl-C: the command has its own session, so Ctrl-C never reaches it
            if not finished:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10.0)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
    result = "failure (no RESULT line)" if finished else "failure (sim timeout)"
    with open(log, errors="replace") as f:
        for line in f:
            if "RESULT " in line:
                result = re.sub(
                    r"\x1b\[[0-9;]*m", "", line.split("RESULT ", 1)[1]
                ).strip()
    # Stopped at the timeout: the task manager still reports what it placed before that
    if not finished and "(sim timeout)" not in result:
        result += " (sim timeout)"
    return result, runner.sim_seconds() - start_sim, time.monotonic() - start_wall


# Reward weights: the knobs that decide what the tuner maximizes
PLACED = 1.0  # per object placed
WASTED_ATTEMPT = -0.2  # per pick or place that failed
SIM_SECOND = -0.002  # per sim second the episode took
DOOR_OPEN = 1.0  # for a door opened 90 deg (sim_door_task_manager), pro rata
DOOR_HIT = -0.01  # per N of the hardest unintended contact


def score(result: str, sim_s: float) -> float:
    """Reward of one episode from its RESULT text, e.g. "success placed 3 attempts 3" or a door's "success angle 95 ... hit 4N"."""
    door = re.search(r"angle (\d+).* hit (\d+)N", result)
    if door:
        angle, hit = map(int, door.groups())
        return DOOR_OPEN * min(angle, 90) / 90 + DOOR_HIT * hit + SIM_SECOND * sim_s
    found = re.search(r"placed (\d+) attempts (\d+)", result)  # none after a timeout
    placed, attempts = map(int, found.groups()) if found else (0, 0)
    return PLACED * placed + WASTED_ATTEMPT * (attempts - placed) + SIM_SECOND * sim_s


if __name__ == "__main__":
    # python3 -m frida_gz_sim.episode_runner: checks the reward
    import math

    assert math.isclose(score("success placed 3 attempts 3", 100.0), 2.8)
    assert math.isclose(score("failure placed 2 attempts 5", 0.0), 1.4)
    assert math.isclose(score("failure (sim timeout)", 900.0), -1.8)
    assert math.isclose(score("failure placed 2 attempts 2 (sim timeout)", 70.0), 1.86)
    door = "success angle 95 final 93 open_door 110s clearance 150mm hit 10N"
    assert math.isclose(score(door, 100.0), 0.7)
