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
import sys
import time
from collections import defaultdict

import rclpy
from frida_gz_sim.episode_runner import DEFAULT_COMMAND, Runner, run_episode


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
            reset = runner.reset_episode()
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
