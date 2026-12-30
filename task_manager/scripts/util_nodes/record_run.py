#!/usr/bin/env python3
"""Runs a task and records a rosbag next to it: record_run.py --task ppc [--depth] -- <command>.

The task always runs: any recording problem is reported and the task goes on without a bag.
"""

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import yaml

SRC = Path(__file__).resolve().parents[3]
TOPICS_FILE = SRC / "task_manager" / "config" / "bag_topics.yaml"
BAGS_DIR = SRC / "logs" / "bags"
MAX_GB = 20.0  # total size of logs/bags
MIN_FREE_GB = 10.0  # free disk that must remain
SPLIT_SECONDS = 60  # a crash can only damage the last file
DISK_CHECK_SECONDS = 5.0
# Docker kills the container 10 s after SIGTERM, so both waits must fit in it
TASK_STOP_SECONDS = 4.0
BAG_STOP_SECONDS = 4.0


def log(message: str):
    print(f"[bag] {message}", flush=True)


def streams(config: dict, depth: bool) -> list[dict]:
    """Camera streams to throttle."""
    return [config["rgb"]] + ([config["depth"]] if depth else [])


def record_command(config: dict, depth: bool, output: Path) -> list[str]:
    topics = config["topics"] + [s["output"] for s in streams(config, depth)]
    return [
        *("ros2", "bag", "record", "--storage", "mcap", "--output", str(output)),
        *("--max-bag-duration", str(SPLIT_SECONDS), "--disable-keyboard-controls"),
        *("--include-hidden-topics", "--topics", *topics),
    ]


def throttle_command(stream: dict) -> list[str]:
    script = Path(__file__).resolve().with_name("topic_throttle.py")
    args = [stream[key] for key in ("input", "output", "type", "rate")]
    return [sys.executable, str(script), *map(str, args)]


def disk_problem(root: Path, max_gb: float, min_free_gb: float) -> str:
    """Why nothing more can be recorded, or '' if there is space."""
    used = sum(f.stat().st_size for f in root.rglob("*") if f.is_file()) / 1e9
    free = shutil.disk_usage(root).free / 1e9
    if used >= max_gb:
        return f"{root} holds {used:.1f} GB, the limit is {max_gb:g} GB"
    if free <= min_free_gb:
        return f"only {free:.1f} GB of disk left, {min_free_gb:g} GB must stay free"
    return ""


class BagRecorder:
    """Owns the recorder processes and run.json. No method raises."""

    def __init__(self, args, root: Path = BAGS_DIR):
        self.args = args
        self.root = root
        self.dir = None
        self.recorder = None
        self.throttles = []
        self.info = {}
        self.next_check = 0.0

    def start(self):
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            problem = disk_problem(self.root, self.args.max_gb, self.args.min_free_gb)
            if problem:
                log(f"NOT RECORDING: {problem}. Move old bags off the robot.")
                return
            config = yaml.safe_load(TOPICS_FILE.read_text())
            now = datetime.now()
            self.dir = self.root / f"{self.args.task}_{now:%Y%m%d_%H%M%S}"
            self.dir.mkdir()
            self.info = {
                "task": self.args.task,
                "commit": self.args.commit,
                "branch": self.args.branch,
                "depth": self.args.depth,
                "start": now.isoformat(timespec="seconds"),
            }
            self._save_info()
            for stream in streams(config, self.args.depth):
                self.throttles.append(self._spawn(throttle_command(stream)))
            self.recorder = self._spawn(record_command(config, self.args.depth, self.dir / "bag"))
            log(f"recording to {self.dir}")
        except Exception as e:  # noqa: BLE001
            log(f"NOT RECORDING: {e!r}")
            self.stop("start failed")

    def _spawn(self, command: list[str]) -> subprocess.Popen:
        """Own session, so Ctrl+C in the terminal does not reach it before the task ends."""
        with open(self.dir / "recorder.log", "a") as output:
            return subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=output,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )

    def check(self):
        """Stops recording if the disk is full or the recorder died."""
        if self.recorder is None or time.monotonic() < self.next_check:
            return
        self.next_check = time.monotonic() + DISK_CHECK_SECONDS
        try:
            if self.recorder.poll() is not None:
                reason = f"recorder exited with code {self.recorder.returncode}"
            else:
                reason = disk_problem(self.root, self.args.max_gb, self.args.min_free_gb)
        except OSError:
            return  # a file moved while it was being measured
        if reason:
            log(f"RECORDING STOPPED, the task goes on: {reason}")
            self.stop(reason)

    def stop(self, reason: str):
        processes = [p for p in (self.recorder, *self.throttles) if p is not None]
        self.recorder, self.throttles = None, []
        for process in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        deadline = time.monotonic() + BAG_STOP_SECONDS
        for process in processes:
            try:
                process.wait(max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                process.kill()
                log("a recorder process did not close in time and was killed")
        if processes:
            self.info["stop_reason"] = reason
            self.info["bag_end"] = datetime.now().isoformat(timespec="seconds")
            self._save_info()

    def finish(self, exit_code: int):
        self.stop("task ended")
        if self.dir is not None:
            self.info["end"] = datetime.now().isoformat(timespec="seconds")
            self.info["exit_code"] = exit_code
            self._save_info()
            log(f"saved {self.dir}")

    def _save_info(self):
        try:
            (self.dir / "run.json").write_text(json.dumps(self.info, indent=2) + "\n")
        except OSError as e:
            log(f"could not write run.json: {e}")


class TaskProcess:
    """The task in its own session; stop signals reach it once, through here."""

    def __init__(self, command: list[str]):
        self.kill_at = None
        self.pending = None
        self.process = None
        for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(number, self._on_signal)
        self.process = subprocess.Popen(command, start_new_session=True)
        if self.pending is not None:
            self._on_signal(self.pending, None)

    def _on_signal(self, number, _frame):
        if self.process is None:
            self.pending = number
            return
        self._send(signal.SIGINT)
        if number != signal.SIGINT and self.kill_at is None:
            self.kill_at = time.monotonic() + TASK_STOP_SECONDS

    def _send(self, number):
        try:
            os.killpg(self.process.pid, number)
        except ProcessLookupError:
            pass

    def wait(self, on_tick) -> int:
        while True:
            try:
                code = self.process.wait(0.5)
                return 128 - code if code < 0 else code
            except subprocess.TimeoutExpired:
                on_tick()
            if self.kill_at is not None and time.monotonic() > self.kill_at:
                self._send(signal.SIGKILL)


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", required=True)
    parser.add_argument("--depth", action="store_true")
    parser.add_argument("--commit", default="unknown")
    parser.add_argument("--branch", default="unknown")
    parser.add_argument("--max-gb", type=float, default=MAX_GB)
    parser.add_argument("--min-free-gb", type=float, default=MIN_FREE_GB)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    args.command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not args.command:
        parser.error("missing the task command after --")
    return args


def main(argv=None, root: Path = BAGS_DIR) -> int:
    args = parse_args(argv)
    bag = BagRecorder(args, root)
    bag.start()
    try:
        code = TaskProcess(args.command).wait(bag.check)
    except OSError as e:
        log(f"could not start the task: {e}")
        code = 127
    bag.finish(code)
    return code


if __name__ == "__main__":
    sys.exit(main())
