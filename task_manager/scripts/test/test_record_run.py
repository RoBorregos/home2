"""Run with: python3 -m pytest task_manager/scripts/test/test_record_run.py"""

import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

UTIL_NODES = Path(__file__).resolve().parents[1] / "util_nodes"
sys.path.insert(0, str(UTIL_NODES))

import record_run  # noqa: E402

CONFIG = yaml.safe_load(record_run.TOPICS_FILE.read_text())
FAKE_RECORDER = "import signal,sys,time; signal.signal(2, lambda *_: sys.exit(0)); time.sleep(60)"


@pytest.fixture
def fake_recorder(monkeypatch):
    """Replaces ros2 and the throttle with a process that exits on SIGINT."""

    def install(code=FAKE_RECORDER):
        command = [sys.executable, "-c", code]
        monkeypatch.setattr(record_run, "record_command", lambda *_: command)
        monkeypatch.setattr(record_run, "throttle_command", lambda *_: command)

    install()
    return install


def run(root, code, *flags):
    exit_code = record_run.main(
        ["--task", "ppc", "--min-free-gb", "0", *flags, "--", sys.executable, "-c", code], root
    )
    runs = list(root.glob("ppc_*/run.json"))
    return exit_code, json.loads(runs[0].read_text()) if runs else None


def test_depth_is_only_recorded_when_asked(tmp_path):
    rgb, depth = CONFIG["rgb"]["output"], CONFIG["depth"]["output"]
    default = record_run.record_command(CONFIG, False, tmp_path)
    assert rgb in default and depth not in default
    assert depth in record_run.record_command(CONFIG, True, tmp_path)


def test_no_raw_images_or_duplicates():
    assert len(CONFIG["topics"]) == len(set(CONFIG["topics"]))
    assert not [t for t in CONFIG["topics"] if "image" in t or "cloud" in t]


def test_exit_code_and_metadata(tmp_path, fake_recorder):
    code, info = run(tmp_path, "raise SystemExit(3)", "--commit", "abc")
    assert code == 3
    assert (info["exit_code"], info["commit"], info["stop_reason"]) == (3, "abc", "task ended")


def test_disk_limit_skips_the_bag_but_runs_the_task(tmp_path, fake_recorder):
    (tmp_path / "old.mcap").write_bytes(b"0" * 1000)
    done = tmp_path / "done"
    code, info = run(tmp_path, f"open({str(done)!r}, 'w')", "--max-gb", "0.0000001")
    assert code == 0 and done.exists() and info is None
    assert (tmp_path / "old.mcap").exists()


def test_disk_limit_during_the_run_only_stops_the_bag(tmp_path, fake_recorder, monkeypatch):
    monkeypatch.setattr(record_run, "DISK_CHECK_SECONDS", 0.1)
    big = str(tmp_path / "big")
    task = f"import time; open({big!r}, 'wb').write(b'0' * 100000); time.sleep(1.5)"
    code, info = run(tmp_path, task, "--max-gb", "0.00005")
    assert code == 0 and "limit" in info["stop_reason"]


def test_recorder_crash_leaves_the_task_running(tmp_path, fake_recorder):
    fake_recorder("raise SystemExit(1)")
    code, info = run(tmp_path, "import time; time.sleep(6)")
    assert code == 0 and "exited with code 1" in info["stop_reason"]


def test_missing_recorder_leaves_the_task_running(tmp_path, monkeypatch):
    monkeypatch.setattr(record_run, "throttle_command", lambda *_: ["/does/not/exist"])
    assert run(tmp_path, "pass")[0] == 0


@pytest.mark.parametrize("number", [signal.SIGINT, signal.SIGTERM, signal.SIGHUP])
def test_stop_signal_reaches_the_task_once_and_closes_the_bag(tmp_path, number):
    task = tmp_path / "task.py"
    task.write_text(
        "import signal, time\n"
        f"log = open({str(tmp_path / 'signals')!r}, 'a', buffering=1)\n"
        "signal.signal(2, lambda *_: log.write('x\\n'))\n"
        "log.write('r\\n')\n"
        "end = time.time() + 2\n"
        "while time.time() < end: time.sleep(0.1)\n"
    )
    wrapper = (
        f"import sys; sys.path.insert(0, {str(UTIL_NODES)!r}); import record_run as r; from pathlib import Path\n"
        f"r.record_command = r.throttle_command = lambda *_: [sys.executable, '-c', {FAKE_RECORDER!r}]\n"
        f"sys.exit(r.main(['--task', 'ppc', '--min-free-gb', '0', '--', sys.executable, {str(task)!r}],"
        f" Path({str(tmp_path)!r})))"
    )
    process = subprocess.Popen([sys.executable, "-c", wrapper], start_new_session=True)
    signals = tmp_path / "signals"
    deadline = time.time() + 10
    while not (signals.exists() and signals.read_text()) and time.time() < deadline:
        time.sleep(0.05)
    os.killpg(process.pid, number)
    assert process.wait(10) == 0
    assert signals.read_text().split() == ["r", "x"]
    (info,) = tmp_path.glob("ppc_*/run.json")
    assert json.loads(info.read_text())["exit_code"] == 0


def test_task_that_ignores_sigterm_is_killed_within_docker_limit(tmp_path):
    task = "import signal, time; signal.signal(2, signal.SIG_IGN); print('up', flush=True); time.sleep(60)"
    command = [sys.executable, "-c", task]
    script = f"import sys; sys.path.insert(0, {str(UTIL_NODES)!r}); import record_run as r; sys.exit(r.TaskProcess({command!r}).wait(lambda: None))"
    process = subprocess.Popen([sys.executable, "-c", script], stdout=subprocess.PIPE)
    process.stdout.readline()
    start = time.time()
    process.terminate()
    assert process.wait(10) == 128 + signal.SIGKILL
    assert time.time() - start < 6
