#!/usr/bin/env python3
"""Benchmark GPSR command confirmation: interpretation after vs during the confirmation.

Times, per command, how long it takes from the end of the user's command until the
interpreted command list is ready:

    baseline  say "Is your command: ...?", wait for "yes", check coherence, interpret
    parallel  coherence + interpretation start before the spoken confirmation

The user's "yes" (reaction + STT lag) is simulated with --human-delay. Talks to the real
speak, is_coherent and command_interpreter services, so it needs the HRI stack up with
ROLE=gpsr (llama.cpp on 11434 and the rbrgs model on 11435).

Usage:
    python3 gpsr_confirm_benchmark.py --reps 2 --out /tmp/gpsr_confirm
"""

import argparse
import csv
import json
import os
import statistics
import time

import rclpy
from frida_constants.hri_constants import (
    COMMAND_INTERPRETER_SERVICE,
    IS_COHERENT_SERVICE,
    SPEAK_SERVICE,
)
from frida_interfaces.srv import CommandInterpreter, IsCoherent, Speak
from rclpy.node import Node

DEFAULT_COMMANDS = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "../../hri/packages/nlp/test/command_interpreter.json",
)
QUESTION = "Is your command: {}? Yes or no?"
SPEED = 1.15
PIPELINES = ["baseline", "parallel"]


class Bench(Node):
    def __init__(self):
        super().__init__("gpsr_confirm_benchmark")
        self.speak = self.create_client(Speak, SPEAK_SERVICE)
        self.coherent = self.create_client(IsCoherent, IS_COHERENT_SERVICE)
        self.interpreter = self.create_client(CommandInterpreter, COMMAND_INTERPRETER_SERVICE)
        for client in (self.speak, self.coherent, self.interpreter):
            if not client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f"Service {client.srv_name} not available")

    def wait(self, future, timeout=60.0):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError("service call timed out")
        return future.result()

    def sleep(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def say(self, text):
        start = time.monotonic()
        self.wait(self.speak.call_async(Speak.Request(text=text, speed=SPEED)))
        return time.monotonic() - start

    def interpret(self, text):
        start = time.monotonic()
        self.wait(self.interpreter.call_async(CommandInterpreter.Request(text=text)))
        return time.monotonic() - start

    def check(self, text):
        start = time.monotonic()
        self.wait(self.coherent.call_async(IsCoherent.Request(text=text)))
        return time.monotonic() - start

    def pipeline(self, name, cmd, human_delay):
        start = time.monotonic()
        if name == "parallel":
            interp = self.interpreter.call_async(CommandInterpreter.Request(text=cmd))
            coh = self.coherent.call_async(IsCoherent.Request(text=cmd))
        tts = self.say(QUESTION.format(cmd))
        self.sleep(human_delay)
        confirmed = time.monotonic() - start
        if name == "parallel":
            self.wait(coh)
            self.wait(interp)
        else:
            self.check(cmd)
            self.interpret(cmd)
        total = time.monotonic() - start
        return {"tts": tts, "confirmed": confirmed, "after_yes": total - confirmed, "total": total}


def stats(values):
    values = sorted(values)
    p90 = values[min(len(values) - 1, int(round(0.9 * (len(values) - 1))))]
    return statistics.mean(values), statistics.median(values), p90


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--commands", default=DEFAULT_COMMANDS)
    parser.add_argument("--reps", type=int, default=2)
    parser.add_argument("--limit", type=int, default=0, help="use only the first N commands")
    parser.add_argument("--human-delay", type=float, default=2.5)
    parser.add_argument("--out", default="gpsr_confirm_results")
    args = parser.parse_args()

    with open(args.commands) as f:
        commands = [c["string_cmd"] for c in json.load(f)]
    if args.limit:
        commands = commands[: args.limit]
    os.makedirs(args.out, exist_ok=True)

    rclpy.init()
    node = Bench()
    node.interpret(commands[0])  # warm-up: first request pays the prompt processing
    rows = []
    try:
        for rep in range(args.reps):
            for i, cmd in enumerate(commands):
                row = {"rep": rep, "idx": i, "words": len(cmd.split()), "command": cmd}
                row["interpret_alone"] = node.interpret(cmd)
                row["coherence_alone"] = node.check(cmd)
                for name in PIPELINES:
                    for key, value in node.pipeline(name, cmd, args.human_delay).items():
                        row[f"{name}_{key}"] = value
                rows.append(row)
                node.get_logger().info(
                    f"[{rep}:{i}] " + " ".join(f"{p}={row[f'{p}_total']:.2f}s" for p in PIPELINES)
                )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if not rows:
        return
    csv_path = os.path.join(args.out, "gpsr_confirm_benchmark.csv")
    with open(csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    metrics = ["interpret_alone", "coherence_alone"] + [
        f"{p}_{k}" for p in PIPELINES for k in ("tts", "confirmed", "after_yes", "total")
    ]
    lines = [
        f"# GPSR confirm benchmark ({len(rows)} runs, human delay {args.human_delay} s)",
        "",
        "| metric | mean (s) | p50 (s) | p90 (s) |",
        "|---|---|---|---|",
    ]
    for m in metrics:
        mean, p50, p90 = stats([r[m] for r in rows])
        lines.append(f"| {m} | {mean:.2f} | {p50:.2f} | {p90:.2f} |")
    saved = [r["baseline_total"] - r["parallel_total"] for r in rows]
    lines.append(
        f"\nSaved per command: mean {statistics.mean(saved):.2f} s, "
        f"p50 {statistics.median(saved):.2f} s"
    )
    summary = "\n".join(lines) + "\n"
    with open(os.path.join(args.out, "summary.md"), "w") as f:
        f.write(summary)
    print(summary)
    print(f"CSV: {csv_path}")


if __name__ == "__main__":
    main()
