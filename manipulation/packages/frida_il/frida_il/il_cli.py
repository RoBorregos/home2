#!/usr/bin/env python3
"""Keyboard client of demo_recorder; the panel shows more. Moving or freeing the arm asks first."""

import os
import select
import sys
import termios
import tty

import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import SetBool, Trigger
from xarm_msgs.srv import SetInt16

HELP = (
    "[s] start  [e] stop+save  [d] discard  [o] open  [c] close gripper"
    "  [r] replay last  [x] cancel replay  [i] instruction  [q] quit"
)


class Cli(Node):
    def __init__(self):
        super().__init__("il_cli")
        self.triggers = {
            key: self.create_client(Trigger, name)
            for key, name in (
                ("s", "/il/start"),
                ("e", "/il/stop"),
                ("d", "/il/discard"),
                ("x", "/il/cancel"),
            )
        }
        self.gripper = self.create_client(SetBool, "/il/gripper")
        self.replay = self.create_client(SetInt16, "/il/replay")
        self.params = self.create_client(SetParameters, "/demo_recorder/set_parameters")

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

    def set_instruction(self, text: str) -> str:
        request = SetParameters.Request(
            parameters=[Parameter("instruction", value=text).to_parameter_msg()]
        )
        return self.call(self.params, request, 5.0)


def read_key(fd, timeout: float = 0.1) -> str:
    """One key without Enter; returns '' after the timeout so the node can spin."""
    ready, _, _ = select.select([fd], [], [], timeout)
    return os.read(fd, 1).decode(errors="ignore").lower() if ready else ""


def confirm(fd, question: str) -> bool:
    print(f"{question} [y/N]")
    termios.tcflush(fd, termios.TCIFLUSH)
    return read_key(fd, 10.0) == "y"


def main(args=None):
    rclpy.init(args=args)
    cli = Cli()
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    replay = None  # future of the running replay
    print(HELP)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(cli, timeout_sec=0.0)
            if replay is not None and replay.done():
                print(cli.describe(replay.result()))
                replay = None
            key = read_key(fd)
            if not key:
                continue
            if key == "q":
                break
            if replay is not None and key != "x":
                print("replay running: [x] cancels it")
            elif key == "s" and not confirm(fd, "Free the arm and record? Hold it"):
                print("not started")
            elif key in cli.triggers:
                print(cli.call(cli.triggers[key], Trigger.Request()))
            elif key in "oc":
                print(cli.call(cli.gripper, SetBool.Request(data=key == "c")))
            elif key == "r":
                if not cli.replay.wait_for_service(timeout_sec=2.0):
                    print("/il/replay unavailable (is demo_recorder running?)")
                elif confirm(fd, "The arm will move and drop what it holds. Clear?"):
                    print("replaying the last demo, [x] cancels")
                    replay = cli.replay.call_async(SetInt16.Request(data=-1))
            elif key == "i":
                termios.tcsetattr(fd, termios.TCSADRAIN, saved)
                text = input("instruction: ").strip()
                tty.setcbreak(fd)
                print(cli.set_instruction(text))
            else:
                print(HELP)
            # Keys typed while a command ran must not run after it
            termios.tcflush(fd, termios.TCIFLUSH)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        cli.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
