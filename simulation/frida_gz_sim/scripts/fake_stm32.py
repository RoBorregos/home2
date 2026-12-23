#!/usr/bin/env python3
"""Fake STM32 of the omnibase: speaks the firmware's serial protocol on a pty.

odrive_dashboard opens the pty like the real ST-Link port. Commands ("1 vx vy wz")
drive the Gazebo base, and the ground-truth motion comes back as the EKF telemetry
lines. Protocol, timings and state machine follow
home-custom-base/firmware/STM32H7_OMNIBASE_CAN_BNO085/CM7/Core/Src/main.c.

Link faults, on /sim/stm32/fault (std_msgs/String):
  unplug <s>            cable out for s seconds; the board loses power and reboots
  unplug <s> keep       same, but the board stays powered (USB-only drop)
  mute                  open port, no telemetry, until the port is reopened
  txstall               port stops accepting writes, until the port is reopened
  cut                   one fat line split by a pause longer than the read timeout
  push <vx> <vy> <wz> <s>  someone moves the base (only while it is not driving)
"""

import json
import math
import os
import pty
import select
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

PERIOD = 0.02  # telemetry_period
FAT_EVERY = 5
BOOT_DELAY = 3.0  # boot_delay_ms; telemetry flows with SM_state 0
CMD_WATCHDOG = 0.3  # CMD_WATCHDOG_TIMEOUT_MS
ODRIVE_WATCHDOG = 0.5  # the ODrives keep the last setpoint this long without the STM32
COAST = 0.3  # then the disarmed wheels roll to a stop
# EKF drift seen on the robot between the reset and the axes arming (x, y, yaw)
BOOT_DRIFT = (0.05, 0.03, 0.12)
# Wheel slip: odometry reads slightly long, so the localizer has something to correct
LINEAR_SLIP, YAW_SLIP = 1.02, 1.01
SM_BOOT, SM_STARTUP, SM_RUNNING = 0, 1, 2


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    yaw = math.remainder(a[2] + b[2], math.tau)
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], yaw)


def relative(a, b):
    """Pose of b seen from a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, math.remainder(b[2] - a[2], math.tau))


class FakeSTM32(Node):
    def __init__(self):
        super().__init__("fake_stm32")
        self.port = self.declare_parameter("port", "/tmp/ttyFakeSTM32").value
        # Heartbeat wait + arming, when the ODrive task blocks and sends nothing
        self.arm_time = self.declare_parameter("arm_time", 1.5).value

        self.truth = None
        self.last_truth = None
        self.twist = (0.0, 0.0, 0.0)
        self.master = None
        self.rx = b""
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = 0.0
        self.ticks = 0
        self.replug_at = None
        self.powered = True
        self.power_lost_at = 0.0
        self.mute = self.stalled = self.cut = False
        self.was_open = False
        self.push = None

        self.cmd_pub = self.create_publisher(Twist, "/sim/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/sim/stm32/state", 10)
        self.create_subscription(Odometry, "/sim/gt_odom", self._on_truth, 10)
        self.create_subscription(String, "/sim/stm32/fault", self._on_fault, 10)
        self._reset()
        self._plug()
        self.create_timer(PERIOD, self._tick)

    # ---- board -----------------------------------------------------------
    def _reset(self):
        self.boot_time = time.monotonic()
        self.odom = (0.0, 0.0, 0.0)
        self.boot_drift_left = 1.0
        self.powered = True
        self.cmd = (0.0, 0.0, 0.0)

    def _sm_state(self):
        up = time.monotonic() - self.boot_time
        if up < BOOT_DELAY:
            return SM_BOOT
        return SM_STARTUP if up < BOOT_DELAY + self.arm_time else SM_RUNNING

    def _on_truth(self, msg):
        p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        self.truth = (p.x, p.y, yaw)
        self.twist = (t.linear.x, t.linear.y, t.angular.z)

    def _integrate(self):
        """Advance the EKF pose with the true motion since the last tick."""
        if self.truth is None:
            return
        if self.last_truth is not None and self.powered:
            dx, dy, dyaw = relative(self.last_truth, self.truth)
            self.odom = compose(
                self.odom, (dx * LINEAR_SLIP, dy * LINEAR_SLIP, dyaw * YAW_SLIP)
            )
            if self._sm_state() == SM_BOOT:
                f = min(PERIOD / BOOT_DELAY, self.boot_drift_left)
                self.boot_drift_left -= f
                self.odom = compose(self.odom, tuple(f * d for d in BOOT_DRIFT))
        self.last_truth = self.truth

    def _drive(self, now):
        if not self.powered:
            lost = now - self.power_lost_at
            k = 1.0 - (lost - ODRIVE_WATCHDOG) / COAST
            v = tuple(c * min(1.0, max(0.0, k)) for c in self.cmd)
        elif self._sm_state() == SM_RUNNING and now - self.cmd_time < CMD_WATCHDOG:
            v = self.cmd
        else:
            v = (0.0, 0.0, 0.0)
        if self.push and not any(v):
            vx, vy, wz, secs, until = self.push
            until = until or now + secs  # counts from when the base stops coasting
            self.push = (vx, vy, wz, secs, until) if now < until else None
            if self.push:
                v = (vx, vy, wz)
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = v
        self.cmd_pub.publish(msg)

    # ---- cable -----------------------------------------------------------
    def _plug(self):
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        os.set_blocking(self.master, False)
        self.slave_name = os.ttyname(slave)
        # Closed on purpose: a hang-up on the master then means "port closed"
        os.close(slave)
        self.rx = b""
        self.was_open = False
        self._unlink()
        os.symlink(self.slave_name, self.port)
        self.get_logger().info(f"Plugged: {self.port} -> {self.slave_name}")

    def _unlink(self):
        if os.path.islink(self.port):
            os.unlink(self.port)

    def _unplug(self):
        self._unlink()
        if self.master is not None:
            os.close(self.master)
        self.master = None
        self.mute = self.stalled = False

    def _flow(self, action):
        fd = os.open(self.slave_name, os.O_RDWR | os.O_NOCTTY)
        termios.tcflow(fd, action)
        os.close(fd)

    def _on_fault(self, msg):
        words = msg.data.split()
        self.get_logger().warn(f"Fault: {msg.data}")
        if words[0] == "unplug":
            self._unplug()
            self.replug_at = time.monotonic() + float(words[1])
            if "keep" not in words:
                self.powered = False
                self.power_lost_at = time.monotonic()
        elif words[0] == "mute":
            self.mute = True
        elif words[0] == "txstall" and self.master is not None:
            self.stalled = True
            self._flow(termios.TCOOFF)
        elif words[0] == "cut":
            self.cut = True
        elif words[0] == "push":
            vx, vy, wz, secs = map(float, words[1:5])
            self.push = (vx, vy, wz, secs, None)
        else:
            self.get_logger().error(f"Unknown fault: {msg.data}")

    def _read(self, now):
        poll = select.poll()
        poll.register(self.master, select.POLLIN)
        events = dict(poll.poll(0)).get(self.master, 0)
        is_open = not events & select.POLLHUP
        if self.was_open and not is_open and (self.mute or self.stalled):
            self.get_logger().info("Port closed by the host: fault cleared")
            if self.stalled:
                self._flow(termios.TCOON)
            self.mute = self.stalled = False
        self.was_open = is_open
        if not events & select.POLLIN:
            return
        try:
            self.rx += os.read(self.master, 4096)
        except OSError:
            return
        *lines, self.rx = self.rx.replace(b"\r", b"\n").split(b"\n")
        for line in lines:
            words = line.split()
            # Like the firmware, commands that arrive before SM_RUNNING are dropped
            if len(words) == 4 and words[0] == b"1" and self._sm_state() == SM_RUNNING:
                try:
                    self.cmd = tuple(float(w) for w in words[1:])
                    self.cmd_time = now
                except ValueError:
                    pass

    def _write(self, text):
        try:
            os.write(self.master, text.encode())
        except OSError:
            pass  # nobody reading: a UART just loses the bytes

    # ---- telemetry -------------------------------------------------------
    def _fields(self, fat):
        x, y, yaw = self.odom
        vx, vy, wz = self.twist
        c, s = math.cos(yaw), math.sin(yaw)
        var = 0.10 + 1e-4 * (time.monotonic() - self.boot_time)
        out = {3: math.degrees(-yaw), 12: -wz, 20: yaw, 21: x, 22: y, 23: 0.0}
        out.update({24: 0.0, 25: 0.0, 26: math.sin(yaw / 2), 27: math.cos(yaw / 2)})
        # The dashboard negates the yaw rate (28)
        out.update({28: -wz, 29: c * vx - s * vy, 30: s * vx + c * vy, 31: vx, 32: vy})
        out.update({33: var, 34: var, 35: 0.01, 36: 0.01, 37: 0.01, 38: 0.01})
        if fat:
            out.update({0: self.cmd[0], 1: self.cmd[1], 2: self.cmd[2]})
            out.update({4: 0.0, 5: 0.0, 6: 0.0, 7: 0.0, 8: out[26], 9: out[27]})
            out.update({i: 0.0 for i in (10, 11, 13, 14, 15, 16, 17, 18, 19)})
            armed = 8 if self._sm_state() == SM_RUNNING else 1
            for axis, node_id in enumerate((40, 34, 33, 36)):
                block = (node_id, 0, armed, 2, 0.0, 0.0, 0, 0, 25.6, 0.0, 0.0, 0.0, 1)
                out.update({39 + 13 * axis + k: v for k, v in enumerate(block)})
            out.update({91: 0, 92: 0.0, 93: 0.0, 94: 0.0, 95: -1})
        out[96] = self._sm_state()
        return sorted(out.items())

    def _line(self, fat):
        return ",".join(
            f"{k}={v}" if isinstance(v, int) else f"{k}={v:.5f}"
            for k, v in self._fields(fat)
        )

    def _tick(self):
        now = time.monotonic()
        self.ticks += 1
        if self.replug_at is not None and now >= self.replug_at:
            self.replug_at = None
            if not self.powered:
                self._reset()
            self._plug()
        self._integrate()
        if self.master is not None and self.powered:
            self._read(now)
            # The arming loop blocks the task that feeds the telemetry
            if not self.mute and self._sm_state() != SM_STARTUP:
                self._write(self._line(False) + "\r\n")
                if self.ticks % FAT_EVERY == 0:
                    line = self._line(True)
                    if self.cut:
                        # Cut inside the axis-0 block: the tail has no odometry
                        self.cut = False
                        at = line.index("39=")
                        self._write(line[:at])
                        time.sleep(0.25)
                        line = line[at:]
                    self._write(line + "\r\n")
        self._drive(now)
        if self.ticks % FAT_EVERY == 0:
            state = {
                "plugged": self.master is not None,
                "open": self.was_open,
                "sm": self._sm_state() if self.powered else None,
                "mute": self.mute,
                "stalled": self.stalled,
                "cmd": self.cmd,
            }
            self.state_pub.publish(String(data=json.dumps(state)))


def main(args=None):
    rclpy.init(args=args)
    node = FakeSTM32()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node._unplug()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
