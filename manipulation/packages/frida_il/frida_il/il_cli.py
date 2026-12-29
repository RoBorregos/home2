#!/usr/bin/env python3
"""Keyboard client of demo_recorder: s start, e stop, d discard, m fold done, g gripper, h start pose, r replay last, i instruction, q quit."""

import select
import sys
import termios
import tty

import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger
from xarm_msgs.srv import SetInt16

HELP = "[s] start  [e] stop+save  [d] discard  [m] fold done  [g] gripper  [h] start pose  [r] replay last  [i] instruction  [q] quit"


class Cli(Node):
    def __init__(self):
        super().__init__("il_cli")
        self.triggers = {
            key: self.create_client(Trigger, name)
            for key, name in (
                ("s", "/il/start"),
                ("e", "/il/stop"),
                ("d", "/il/discard"),
                ("m", "/il/mark"),
                ("g", "/il/gripper"),
                ("h", "/il/home"),
            )
        }
        self.replay = self.create_client(SetInt16, "/il/replay")
        self.params = self.create_client(SetParameters, "/demo_recorder/set_parameters")

    def call(self, client, request, timeout: float = 120.0) -> str:
        if not client.wait_for_service(timeout_sec=2.0):
            return f"{client.srv_name} unavailable (is demo_recorder running?)"
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            return "timed out"
        result = future.result()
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


def read_key(fd) -> str:
    """One key without Enter; returns '' after 0.1 s so the node can spin."""
    ready, _, _ = select.select([sys.stdin], [], [], 0.1)
    return sys.stdin.read(1) if ready else ""


def main(args=None):
    rclpy.init(args=args)
    cli = Cli()
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    print(HELP)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(cli, timeout_sec=0.0)
            key = read_key(fd).lower()
            if key in cli.triggers:
                print(cli.call(cli.triggers[key], Trigger.Request()))
            elif key == "r":
                print("replaying the last demo...")
                print(cli.call(cli.replay, SetInt16.Request(data=-1), 600.0))
            elif key == "i":
                termios.tcsetattr(fd, termios.TCSADRAIN, saved)
                text = input("instruction: ").strip()
                tty.setcbreak(fd)
                print(cli.set_instruction(text))
            elif key == "q":
                break
            elif key:
                print(HELP)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        cli.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
