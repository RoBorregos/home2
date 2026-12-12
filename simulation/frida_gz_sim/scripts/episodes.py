#!/usr/bin/env python3
"""Runs episodes back to back on one running sim, for tuning without relaunching it; sim time only.

    ros2 run frida_gz_sim episodes.py -n 20 --params tune.json [-- <episode command>]

Needs a sim started with --rl (sim_time_only:=true), so the sim nodes and the pick pipeline time
every wait on sim time. Each episode: /sim/episode/reset (the first run saves the scene instead),
parameters drawn at random from --params ({"/node": {"param": [values]}}), the episode command
(default: the pick-and-place task manager on sim time), then its last "RESULT ..." line goes to
episodes.jsonl with the parameters and sim seconds (wall seconds only as a throughput figure).
The summary gives the success rate per parameter value.
"""

import argparse
import json
import os
import random
import re
import signal
import subprocess
import sys
import time
from collections import defaultdict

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
        """True when the sim was started with --rl (the xArm emulator's sim_time_only)."""
        request = GetParameters.Request(names=["sim_time_only"])
        result = self.call(
            GetParameters, "/xarm_velocity_sim/get_parameters", request, 10.0
        )
        return bool(result and result.values and result.values[0].bool_value)


def run_episode(runner: Runner, command: list[str], log: str, timeout: float):
    """Runs the command for up to `timeout` sim seconds; returns (RESULT text, sim s, wall s)."""
    start_sim, start_wall = runner.sim_seconds(), time.monotonic()
    with open(log, "w") as out:
        process = subprocess.Popen(
            command, stdout=out, stderr=subprocess.STDOUT, start_new_session=True
        )
        finished = runner.wait(lambda: process.poll() is not None, timeout)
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
    return result, runner.sim_seconds() - start_sim, time.monotonic() - start_wall


def summarize(rows: list[dict]) -> str:
    ok = [r for r in rows if r["result"].startswith("success")]
    count = max(len(rows), 1)
    lines = [
        f"{len(ok)}/{len(rows)} episodes succeeded, mean {sum(r['sim_s'] for r in rows) / count:.0f} s sim "
        f"+ {sum(r['reset_s'] for r in rows) / count:.0f} s sim reset ({sum(r['wall_s'] for r in rows) / count:.0f} s wall)"
    ]
    by_value = defaultdict(list)
    for r in rows:
        for node, values in r["params"].items():
            for name, value in values.items():
                by_value[f"{node} {name}={value}"].append(
                    r["result"].startswith("success")
                )
    for key, wins in sorted(by_value.items()):
        lines.append(f"  {key}: {sum(wins)}/{len(wins)}")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-n", "--count", type=int, default=10, help="episodes to run")
    parser.add_argument("--params", default="", help="JSON {node: {param: [values]}}")
    parser.add_argument(
        "--seed", type=int, default=0, help="seed of the parameter draws"
    )
    parser.add_argument(
        "--timeout", type=float, default=900.0, help="sim s per episode"
    )
    parser.add_argument("--out", default="", help="folder for episodes.jsonl and logs")
    parser.add_argument(
        "command", nargs=argparse.REMAINDER, help="-- <episode command>"
    )
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    command = command or DEFAULT_COMMAND
    space = {}
    if args.params:
        with open(args.params) as f:
            space = json.load(f)
    domain = os.environ.get("ROS_DOMAIN_ID", "0")
    out = (
        args.out
        or f"/workspace/sim_logs/episodes/{time.strftime('%Y%m%d_%H%M%S')}_domain{domain}"
    )
    rng = random.Random(args.seed)

    rclpy.init()
    runner = Runner()
    # Sim time starts with the first /clock; limits taken before it would expire at once
    deadline = time.monotonic() + 30.0
    while runner.sim_seconds() == 0.0 and time.monotonic() < deadline:
        pass
    if not runner.sim_time_only():
        print(
            "The sim is not on sim time only: start it with --rl (sim_time_only:=true)"
        )
        runner.destroy_node()
        rclpy.try_shutdown()
        sys.exit(2)
    os.makedirs(out, exist_ok=True)
    rows = []
    try:
        for episode in range(args.count):
            started = runner.sim_seconds()
            reset = runner.trigger("/sim/episode/reset")
            if reset is not None and reset.message.startswith("nothing saved"):
                reset = runner.trigger("/sim/episode/save")
            if reset is None or not reset.success:
                print(
                    f"episode {episode}: reset failed ({reset.message if reset else 'no service'}), stopping"
                )
                break
            params = {
                node: {name: rng.choice(values) for name, values in names.items()}
                for node, names in space.items()
            }
            if not all(runner.set_params(node, v) for node, v in params.items()):
                print(f"episode {episode}: could not set {params}, stopping")
                break
            reset_s = runner.sim_seconds() - started
            log = os.path.join(out, f"episode_{episode:03d}.log")
            result, sim_s, wall_s = run_episode(runner, command, log, args.timeout)
            row = {
                "episode": episode,
                "params": params,
                "result": result,
                "sim_s": round(sim_s, 1),
                "reset_s": round(reset_s, 1),
                "wall_s": round(wall_s, 1),
            }
            rows.append(row)
            with open(os.path.join(out, "episodes.jsonl"), "a") as f:
                f.write(json.dumps(row) + "\n")
            print(
                f"episode {episode}: {result} | {sim_s:.0f} s sim, reset {reset_s:.0f} s sim, "
                f"{wall_s:.0f} s wall | {params}",
                flush=True,
            )
    except KeyboardInterrupt:
        pass
    finally:
        runner.destroy_node()
        rclpy.try_shutdown()
    print(summarize(rows))
    print(f"episodes: {out}/episodes.jsonl")


if __name__ == "__main__":
    main()
