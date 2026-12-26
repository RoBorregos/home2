#!/usr/bin/env python3
"""HRIC dry run: the real HRIC task manager and HRI (TTS/STT/LLM) against sim_guest.py, with
vision/navigation/manipulation mocked. A JSON profile adds EXTRA seconds (on top of each mock's
own delay, e.g. nav.move_to_location sleeps 5 s) and forced failures per call:

    {"nav": {"move_to_location": {"delay": [20, 6], "by_args": {"living_room|": [7, 3]}}},
     "vision": {"detect_hand": {"delay": 1, "fail": 2}, "isPerson": {"return": true}}}

  number = seconds; [mean, sd] = gaussian seconds; "by_args" = delay by the call's arguments
  joined with "|"; "fail": n = the first n calls fail; "return" = never call the real method
  (for methods that are not mockable, like vision.isPerson). Keys starting with "_" are notes.

Env: DELAYS=<profile.json> TIME_LIMIT=420 SEED=1 DOORBELL=3 (s after arming, -1 = never)
MOCK_AREAS=vision,navigation,manipulation (in Gazebo: vision,hri to time the real calls)
HAND_POINT=x,y,z,frame (what the mocked detect_hand returns). Profiled calls log "[CALL] <s>".

    # in home2-hri-ros-l4t, HRI up with ./run.sh hri --hric
    B=/workspace/src/hri/benchmarks/sim_guest
    python3 $B/sim_guest.py --ros-args -p wav_dir:=<wavs> -p answer_on_try:=1 &
    PYTHONPATH=/workspace/src/task_manager:/workspace/src/task_manager/scripts:$PYTHONPATH \
      DELAYS=$B/profiles/real.json python3 $B/hric_dryrun.py > hric_tm.log
"""

import functools
import json
import os
import random
import sys
import threading
import time

import hric_task_manager as hric
import rclpy
from task_manager.utils.status import Status
from task_manager.utils.subtask_manager import SubtaskManager

PROFILE = {}
if os.environ.get("DELAYS"):
    with open(os.environ["DELAYS"]) as f:
        PROFILE = json.load(f)
random.seed(int(os.environ.get("SEED", "0")))


def failed(value):
    """The failure version of a mock's success value."""
    if isinstance(value, Status):
        return Status.EXECUTION_ERROR
    if isinstance(value, tuple) and value and isinstance(value[0], Status):
        return (Status.EXECUTION_ERROR, *value[1:])
    if isinstance(value, bool):
        return not value
    return value


def patch(fn, spec):
    if not isinstance(spec, dict):
        spec = {"delay": spec}
    delay, fails = spec.get("delay", 0), [spec.get("fail", 0)]

    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        d = spec.get("by_args", {}).get("|".join(map(str, args)), delay)
        d = random.gauss(*d) if isinstance(d, list) else d
        time.sleep(max(d, 0))
        t = time.monotonic()
        value = spec["return"] if "return" in spec else fn(*args, **kwargs)
        print(f"[CALL] {fn.__qualname__} {time.monotonic() - t:.2f}", flush=True)
        if fails[0] > 0:
            fails[0] -= 1
            return failed(value)
        return value

    return wrapper


def make_subtask_manager(node, task, mock_areas=None):
    sm = SubtaskManager(
        node,
        task,
        os.environ.get("MOCK_AREAS", "vision,navigation,manipulation").split(","),
    )
    if os.environ.get("HAND_POINT"):
        from geometry_msgs.msg import PointStamped

        x, y, z, frame = os.environ["HAND_POINT"].split(",")
        hand = PointStamped()
        hand.header.frame_id = frame
        hand.point.x, hand.point.y, hand.point.z = float(x), float(y), float(z)
        PROFILE.setdefault("vision", {})["detect_hand"] = {
            "return": (Status.EXECUTION_SUCCESS, hand)
        }
    for area, methods in PROFILE.items():
        if area.startswith("_"):  # notes, e.g. "_source"
            continue
        obj = getattr(sm, area)
        for name, spec in methods.items():
            setattr(obj, name, patch(getattr(obj, name), spec))
    ring = float(os.environ.get("DOORBELL", "3"))
    arm = sm.hri.arm_door_detection

    def arm_and_ring(armed: bool):
        result = arm(armed)
        if armed and ring >= 0:
            threading.Timer(
                ring,
                lambda: (
                    setattr(sm.hri, "last_door_event", "doorbell"),
                    setattr(sm.hri, "door_event_detected", True),
                ),
            ).start()
        return result

    sm.hri.arm_door_detection = arm_and_ring
    return sm


def main():
    hric.SubtaskManager = make_subtask_manager
    rclpy.init(args=sys.argv)
    node = hric.HRIC_TM()
    node.subtask_manager.hri.start_button_clicked = True
    node.time_limit = float(os.environ.get("TIME_LIMIT", "420"))
    try:
        while rclpy.ok() and node.running_task:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    assert failed(Status.EXECUTION_SUCCESS) == Status.EXECUTION_ERROR
    assert failed((Status.EXECUTION_SUCCESS, 3.0)) == (Status.EXECUTION_ERROR, 3.0)
    assert failed(True) is False
    main()
