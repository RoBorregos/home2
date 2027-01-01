#!/usr/bin/env python3
"""Keyboard client of demo_recorder: s start, e stop, d discard, c/o close/open gripper, r replay last, i instruction, q quit."""

import json
import os
import select
import sys
import termios
import time
import tty

import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from xarm_msgs.srv import SetInt16

HELP = "[s] start  [e] stop+save  [d] discard  [c] close  [o] open gripper  [r] replay last  [i] instruction  [q] quit"


class Cli(Node):
    def __init__(self):
        super().__init__("il_cli")
        self.triggers = {
            key: self.create_client(Trigger, name)
            for key, name in (
                ("s", "/il/start"),
                ("e", "/il/stop"),
                ("d", "/il/discard"),
            )
        }
        self.gripper = self.create_client(SetBool, "/il/gripper")
        self.cancel = self.create_client(Trigger, "/il/cancel")
        self.problem = ""
        self.create_subscription(String, "/il/status", self._on_status, 1)
        self.replay = self.create_client(SetInt16, "/il/replay")
        self.params = self.create_client(SetParameters, "/demo_recorder/set_parameters")

    def _on_status(self, msg: String):
        problem = json.loads(msg.data).get("problem", "")
        if problem and problem != self.problem:
            print(f"DROPPED: {problem}. If the arm is still loose, [d] locks it")
        self.problem = problem

    def call(self, client, request, timeout: float = 120.0) -> str:
        if not client.wait_for_service(timeout_sec=2.0):
            return f"{client.srv_name} unavailable (is demo_recorder running?)"
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return self.describe(future.result()) if future.done() else "timed out"

    @staticmethod
    def describe(result) -> str:
        if hasattr(result, "success"):
            return f"{'ok' if result.success else 'FAILED'}: {result.message}"
        if hasattr(result, "ret"):
            return f"{'ok' if result.ret == 0 else 'FAILED'}: {result.message}"
        return "ok" if all(r.successful for r in result.results) else "FAILED"

    def run_replay(self, fd) -> str:
        """Replays the last demo; any key, or Ctrl+C, stops it."""
        if not self.replay.wait_for_service(timeout_sec=2.0):
            return "/il/replay unavailable (is demo_recorder running?)"
        print("replaying the last demo, ANY KEY STOPS IT...")
        future = self.replay.call_async(SetInt16.Request(data=-1))
        end = time.monotonic() + 1800.0
        while not future.done():
            try:
                rclpy.spin_once(self, timeout_sec=0.0)
                stop = pressed(fd)
            except KeyboardInterrupt:
                stop = True
            if time.monotonic() > end:
                return f"no answer, stopping: {self.call(self.cancel, Trigger.Request(), 5.0)}"
            if stop:
                reply = self.call(self.cancel, Trigger.Request(), 5.0)
                print(reply if reply.startswith("ok") else f"{reply}. USE THE E-STOP")
        return self.describe(future.result())

    def set_instruction(self, text: str) -> str:
        request = SetParameters.Request(
            parameters=[Parameter("instruction", value=text).to_parameter_msg()]
        )
        return self.call(self.params, request, 5.0)


def pressed(fd) -> bytes:
    """Whatever was typed in the last 0.1 s, so the node can spin in between."""
    ready, _, _ = select.select([fd], [], [], 0.1)
    return os.read(fd, 64) if ready else b""


def read_key(fd) -> str:
    """One key without Enter; arrows and pasted text are ignored."""
    typed = pressed(fd)
    return typed.decode(errors="ignore").lower() if len(typed) == 1 else ""


def confirm(fd, text: str) -> bool:
    print(f"{text} [y] yes, any other key no")
    termios.tcflush(fd, termios.TCIFLUSH)
    while not (typed := pressed(fd)):
        pass
    if typed.lower() == b"y":
        return True
    print("nothing done")
    return False


def main(args=None):
    # Ctrl+C must leave ROS up, or a running replay could not be cancelled
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    cli = Cli()
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    print(HELP)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(cli, timeout_sec=0.0)
            key = read_key(fd)
            if key == "s" and not confirm(
                fd, "The arm goes loose and can drop: hold it. Start?"
            ):
                continue
            if key in cli.triggers:
                print(cli.call(cli.triggers[key], Trigger.Request()))
            elif key in ("c", "o"):
                print(cli.call(cli.gripper, SetBool.Request(data=key == "c")))
            elif key == "r":
                if confirm(
                    fd,
                    "The arm moves on its own, does not avoid obstacles and may drop"
                    " what it holds. Clear the table and step back. Replay?",
                ):
                    print(cli.run_replay(fd))
            elif key == "i":
                termios.tcsetattr(fd, termios.TCSADRAIN, saved)
                text = input("instruction: ").strip()
                tty.setcbreak(fd)
                print(cli.set_instruction(text))
            elif key == "q":
                break
            elif key:
                print(HELP)
            if key:  # keys typed during a command must not run after it
                termios.tcflush(fd, termios.TCIFLUSH)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        cli.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
