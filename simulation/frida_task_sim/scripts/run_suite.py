#!/usr/bin/env python3
"""Runs several seeded scenarios, one after another or in parallel, and summarizes their scores.

    ros2 run frida_task_sim run_suite.py --tasks ppc,hric --seeds 1,2,3 --jobs 2

Exit code: 0 all runs scored, 2 at least one infrastructure failure.
"""

import argparse
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from queue import Queue

# DDS domain of the first parallel run when the container sets none
BASE_DOMAIN = 77


def job_env(slot: int) -> dict:
    """Own DDS domain and Gazebo partition, so parallel stacks never see each other."""
    domain = int(os.environ.get("ROS_DOMAIN_ID") or BASE_DOMAIN) + slot
    partition = f"{os.environ.get('GZ_PARTITION') or 'suite'}_{slot}"
    return dict(os.environ, ROS_DOMAIN_ID=str(domain), GZ_PARTITION=partition)


def run_one(task: str, seed: int, out: str, env: dict, log=None) -> dict:
    """Run one scenario in its own process and return its score (or the failure)."""
    code = subprocess.run(
        [
            "ros2",
            "run",
            "frida_task_sim",
            "run_scenario.py",
            "--task",
            task,
            "--seed",
            str(seed),
            "--out",
            out,
        ],
        check=False,
        env=env,
        stdout=log,
        stderr=subprocess.STDOUT if log else None,
    ).returncode
    score_file = os.path.join(out, "score.json")
    if not os.path.exists(score_file):
        return {
            "task": task,
            "seed": seed,
            "total": 0,
            "max_in_sim": 0,
            "real_time_factor": 0.0,
            "status": "no score written",
            "code": code,
        }
    with open(score_file) as f:
        score = json.load(f)
    return {
        **{
            k: score[k]
            for k in (
                "task",
                "seed",
                "total",
                "max_in_sim",
                "real_time_factor",
                "status",
            )
        },
        "code": code,
    }


def summarize(results: list[dict]) -> str:
    lines = [
        "# Task simulation suite",
        "",
        "| Task | Seed | Score | Reachable in sim | Speed | Status |",
        "|---|---:|---:|---:|---:|---|",
    ]
    for r in results:
        lines.append(
            f"| {r['task']} | {r['seed']} | {r['total']} | {r['max_in_sim']} | {r['real_time_factor']:.2f}x | {r['status']} |"
        )
    lines.append("")
    for task in sorted({r["task"] for r in results}):
        scores = [r["total"] for r in results if r["task"] == task and r["code"] == 0]
        if scores:
            lines.append(
                f"**{task}**: mean {sum(scores) / len(scores):.0f}, min {min(scores)}, max {max(scores)} over {len(scores)} run(s)"
            )
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tasks", default="ppc")
    parser.add_argument("--seeds", default="1,2,3")
    parser.add_argument("--out", default="")
    parser.add_argument(
        "--jobs", type=int, default=1, help="scenarios running at the same time"
    )
    args = parser.parse_args()
    out = args.out or f"/workspace/sim_logs/runs/suite_{time.strftime('%Y%m%d_%H%M%S')}"
    os.makedirs(out, exist_ok=True)
    slots = Queue()
    for slot in range(args.jobs):
        slots.put(slot)

    def job(task: str, seed: int) -> dict:
        slot = slots.get()
        run_dir = os.path.join(out, f"{task}_seed{seed}")
        try:
            if args.jobs == 1:
                return run_one(task, seed, run_dir, dict(os.environ))
            # Parallel timelines would mix in the terminal
            print(f"{task} seed {seed} -> {run_dir}.log", flush=True)
            with open(f"{run_dir}.log", "w") as log:
                return run_one(task, seed, run_dir, job_env(slot), log)
        finally:
            slots.put(slot)

    results = []
    with ThreadPoolExecutor(args.jobs) as pool:
        futures = [
            pool.submit(job, task, int(seed))
            for task in args.tasks.split(",")
            for seed in args.seeds.split(",")
        ]
        for future in futures:
            results.append(future.result())
            with open(os.path.join(out, "summary.json"), "w") as f:
                json.dump(results, f, indent=2)
            with open(os.path.join(out, "summary.md"), "w") as f:
                f.write(summarize(results))
    print(summarize(results))
    print(f"summary: {out}/summary.md")
    sys.exit(2 if any(r["code"] != 0 for r in results) else 0)


if __name__ == "__main__":
    main()
