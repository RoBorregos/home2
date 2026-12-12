#!/usr/bin/env python3
"""Runs episodes back to back on one running sim, for tuning without relaunching it; sim time only.

    ros2 run frida_gz_sim episodes.py -n 20 --params tune.json [--tune 4] [-- <episode command>]

Needs a sim started with --rl (sim_time_only:=true), so the sim nodes and the pick pipeline time
every wait on sim time. Each episode: /sim/episode/reset (the first run saves the scene instead),
parameters drawn at random from --params ({"/node": {"param": [values] or {"low": a, "high": b}}}),
the episode command (default: the pick-and-place task manager on sim time), then its last
"RESULT ..." line goes to episodes.jsonl with the parameters and sim seconds (wall seconds only as
a throughput figure). The summary gives the success rate per listed parameter value.

--tune K draws with Optuna's GP sampler instead: -n trials of K episodes, each trial scored by the
mean pnp_env reward. The study is kept in <out>/optuna.journal, so rerunning with the same --out resumes it.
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


def draw(key: str, values, rng: random.Random, trial=None):
    """One value of a parameter: from the Optuna trial when tuning, else at random."""
    if isinstance(values, dict):  # {"low": a, "high": b}: a float range
        if trial:
            return trial.suggest_float(key, values["low"], values["high"])
        return rng.uniform(values["low"], values["high"])
    return trial.suggest_categorical(key, values) if trial else rng.choice(values)


def summarize(rows: list[dict], space: dict) -> str:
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
                if not isinstance(space[node][name], list):
                    continue  # a range: every value differs
                by_value[f"{node} {name}={value}"].append(
                    r["result"].startswith("success")
                )
    for key, wins in sorted(by_value.items()):
        lines.append(f"  {key}: {sum(wins)}/{len(wins)}")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "-n",
        "--count",
        type=int,
        default=10,
        help="episodes to run (trials with --tune)",
    )
    parser.add_argument(
        "--params", default="", help='JSON {node: {param: [values] or {"low", "high"}}}'
    )
    parser.add_argument(
        "--tune", type=int, default=0, help="Optuna GP tuning, K episodes per trial"
    )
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
    if args.tune and not args.params:
        parser.error("--tune needs --params")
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
    jsonl = os.path.join(out, "episodes.jsonl")
    first = sum(1 for _ in open(jsonl)) if os.path.exists(jsonl) else 0  # resumed --out
    rows, study, trial = [], None, None
    if args.tune:
        import optuna
        from frida_gz_sim.pnp_env import score
        from optuna.storages import JournalStorage
        from optuna.storages.journal import JournalFileBackend

        study = optuna.create_study(
            study_name="tune",
            direction="maximize",
            sampler=optuna.samplers.GPSampler(seed=args.seed),
            storage=JournalStorage(
                JournalFileBackend(os.path.join(out, "optuna.journal"))
            ),
            load_if_exists=True,
        )
    try:
        for episode in range(first, first + args.count * max(args.tune, 1)):
            if study and (episode - first) % args.tune == 0:
                trial, rewards = study.ask(), []
            started = runner.sim_seconds()
            reset = runner.reset_episode()
            if reset is None or not reset.success:
                print(
                    f"episode {episode}: reset failed ({reset.message if reset else 'no service'}), stopping"
                )
                break
            params = {
                node: {
                    name: draw(f"{node} {name}", values, rng, trial)
                    for name, values in names.items()
                }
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
            if study:  # a trial's suggestions repeat for its K episodes
                rewards.append(score(result, sim_s))
                row.update(trial=trial.number, reward=round(rewards[-1], 3))
                if len(rewards) == args.tune:
                    study.tell(trial, sum(rewards) / len(rewards))
            rows.append(row)
            with open(jsonl, "a") as f:
                f.write(json.dumps(row) + "\n")
            print(
                f"episode {episode}: {result} | {sim_s:.0f} s sim, reset {reset_s:.0f} s sim, "
                f"{wall_s:.0f} s wall | {params}",
                flush=True,
            )
    except KeyboardInterrupt:
        pass
    finally:
        if trial and len(rewards) < args.tune:  # stopped mid-trial: close it as failed
            study.tell(trial, state=optuna.trial.TrialState.FAIL)
        runner.destroy_node()
        rclpy.try_shutdown()
    print(summarize(rows, space))
    if study and study.best_trials:
        best = study.best_trial
        print(f"best trial {best.number}: mean reward {best.value:.2f} | {best.params}")
    print(f"episodes: {jsonl}")


if __name__ == "__main__":
    main()
