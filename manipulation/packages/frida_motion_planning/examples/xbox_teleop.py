#!/usr/bin/env python3
"""Xbox teleop through the xArm ROS driver: Cartesian velocity (mode 5), back to mode 1 when it is off."""

import json
import math
import signal
import time

import rclpy
from frida_constants.manipulation_constants import (
    CARTESIAN_VELOCITY_MODE,
    GRASP_LINK_FRAME,
    GRIPPER_IO,
    GRIPPER_REACH,
    MOVEIT_MODE,
    XARM_POSITION_MODE,
    XARM_ROBOT_STATES_TOPIC,
    XARM_SET_DIGITAL_TGPIO_SERVICE,
    XARM_SET_SERVO_ANGLE_SERVICE,
    XARM_SETMODE_SERVICE,
    XARM_SETSTATE_SERVICE,
    XARM_TGPIO_RESET_SERVICE,
)
from frida_constants.xarm_configurations import TABLE_STARE
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from uf_teleop_core.teleop import XboxTeleopDevice
from xarm_msgs.msg import RobotMsg
from xarm_msgs.srv import MoveJoint, MoveVelocity, SetDigitalIO, SetInt16

PERIOD = 1 / 30  # s
WATCHDOG = 0.2  # s without commands until the arm stops itself (firmware >= 1.8)
LONG_PRESS = 0.5  # s
DISCARD_PRESS = 1.0  # s holding A + B; one alone is held to tilt
STALE = 1.0  # s without robot_states before teleop turns off
MAX_SPEEDS = (200, 200, 200, 30, 30, 30)  # mm/s and deg/s at full stick
JOG_SPEED = 50  # mm/s while the D-pad is pressed
DIRECTION = 90  # FRIDA's front is the arm's -y
HOME_SPEED = math.radians(45)
BRAKE_GAIN = 2.0  # 1/s, descent speed allowed per metre above min_height


class XboxTeleop(Node):
    def __init__(self, device):
        super().__init__("xbox_teleop")
        self.device = device
        # Lowest fingertip height over base_link (m); set it to the table in use
        self.declare_parameter("min_height", 0.70)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.robot, self.robot_time = None, 0.0
        self.create_subscription(RobotMsg, XARM_ROBOT_STATES_TOPIC, self._on_robot, 10)
        self.set_mode = self.create_client(SetInt16, XARM_SETMODE_SERVICE)
        self.set_state = self.create_client(SetInt16, XARM_SETSTATE_SERVICE)
        self.tgpio_reset = self.create_client(SetInt16, XARM_TGPIO_RESET_SERVICE)
        self.velocity = self.create_client(
            MoveVelocity, "/xarm/vc_set_cartesian_velocity"
        )
        self.move_joints = self.create_client(MoveJoint, XARM_SET_SERVO_ANGLE_SERVICE)
        self.gripper_io = self.create_client(
            SetDigitalIO, XARM_SET_DIGITAL_TGPIO_SERVICE
        )
        # The demo recorder moves the gripper itself, so the demo stores it
        self.recorder_gripper = self.create_client(SetBool, "/il/gripper")
        self.create_subscription(String, "/il/status", self._on_recorder, 1)
        self.recorder = {
            name: self.create_client(Trigger, f"/il/{name}")
            for name in ("start", "stop", "discard")
        }
        self.command = None  # (name, future) of the last one, until its reply is shown
        self.recording, self.task = False, ""
        self.bad_demo = ""  # why the recorder dropped the running demo
        self.active = False
        self.homing = False
        self.combo_done = False  # one toggle per View + Menu press
        self.z_sign = 1
        self.dpad_mode = False  # tap B: D-pad = plane, right stick = height
        self.used = set()  # buttons held to lock an axis: releasing them is not a tap
        self.closed = 0
        self.last = {}  # buttons of the previous cycle
        self.pressed_at = {}
        self.velocity_future = None

    def _on_robot(self, msg):
        self.robot, self.robot_time = msg, time.monotonic()

    def _on_recorder(self, msg):
        status = json.loads(msg.data)
        if status["gripper"] is not None:  # the panel can move it too
            self.closed = status["gripper"]
        if self.recording and not status["recording"]:
            self.bad_demo = status["problem"]  # step() lets go: no services from here
        self.recording = bool(status["recording"])
        self.task = status["instruction"].strip()

    # --- arm --------------------------------------------------------------
    def _wait(self, done, seconds):
        end = time.monotonic() + seconds
        while not done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        return done()

    def _call(self, client, request, timeout=5.0):
        """The reply, or None when the driver did not answer or refused."""
        if not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error(f"{client.srv_name} unavailable")
            return None
        future = client.call_async(request)
        self._wait(future.done, timeout)
        reply = future.result() if future.done() else None
        if reply is None or getattr(reply, "ret", 0) != 0:
            self.get_logger().error(f"{client.srv_name} failed: {reply}")
            return None
        return reply

    def _enter_mode(self, *modes):
        for mode in modes:
            for client, value in ((self.set_mode, mode), (self.set_state, 0)):
                if self._call(client, SetInt16.Request(data=value)) is None:
                    return False
            if not self._wait(lambda: self.robot and self.robot.mode == mode, 2.0):
                self.get_logger().error(f"the arm did not reach mode {mode}")
                return False
        return True

    def send_velocity(self, speeds):
        """One command in flight at a time; WATCHDOG stops the arm if they cease."""
        if self.velocity_future is not None and not self.velocity_future.done():
            return
        self.velocity_future = self.velocity.call_async(
            MoveVelocity.Request(
                speeds=[float(s) for s in speeds],
                is_tool_coord=False,
                duration=WATCHDOG,
            )
        )

    def activate(self):
        # Otherwise every mode switch resets the tool output and opens the gripper
        if self._call(self.tgpio_reset, SetInt16.Request(data=0)) is None:
            return
        self.dpad_mode = False
        self.active, self.z_sign = True, 1  # before the switch: Ctrl+C has to undo it
        if not self._enter_mode(XARM_POSITION_MODE, CARTESIAN_VELOCITY_MODE):
            self.deactivate("could not enter velocity mode")
            return
        tip = self.tip_height()
        limit = self.get_parameter("min_height").value
        self.get_logger().warn(
            f"Teleop ON, Z/yaw up. Fingertips at {tip if tip is None else round(tip, 3)} m, limit {limit} m"
        )

    def deactivate(self, reason, restore=True):
        """Stop the arm and give it back to MoveIt; restore=False when someone else took it."""
        homing, self.active, self.homing = self.homing, False, False
        self.get_logger().warn(f"Teleop OFF: {reason}")
        if restore:
            if not homing:  # set_mode stops a homing move
                self._call(
                    self.velocity,
                    MoveVelocity.Request(speeds=[0.0] * 6, duration=WATCHDOG),
                )
            if not self._enter_mode(XARM_POSITION_MODE, MOVEIT_MODE):
                self.get_logger().error("ARM NOT BACK IN MODE 1")

    def go_home(self):
        self.get_logger().warn("Moving to table_stare while Menu is held")
        angles = [math.radians(a) for a in TABLE_STARE["joints"].values()]
        request = MoveJoint.Request(
            angles=angles, speed=HOME_SPEED, acc=math.radians(500), wait=False
        )
        self.homing = True
        if (
            not self._enter_mode(XARM_POSITION_MODE)
            or self._call(self.move_joints, request) is None
        ):
            self.deactivate("could not move to table_stare")

    def toggle_gripper(self):
        if self.recorder_gripper.service_is_ready():
            request = SetBool.Request(data=not self.closed)
            reply = self._call(self.recorder_gripper, request)
            if reply is not None and reply.success:
                self.closed = int(request.data)
            else:
                self.get_logger().error("the recorder did not move the gripper")
            return
        request = SetDigitalIO.Request(ionum=GRIPPER_IO, value=1 - self.closed)
        if self._call(self.gripper_io, request) is not None:
            self.closed = 1 - self.closed

    # --- minimum height ---------------------------------------------------
    def _fresh_tf(self, target, source):
        try:
            tf = self.tf_buffer.lookup_transform(target, source, rclpy.time.Time())
        except TransformException:
            return None
        age = self.get_clock().now() - rclpy.time.Time.from_msg(tf.header.stamp)
        return None if age.nanoseconds / 1e9 > STALE else tf.transform

    def tip_height(self):
        """Fingertip height over base_link (m); None without a fresh TF."""
        tf = self._fresh_tf("base_link", GRASP_LINK_FRAME)
        if tf is None:
            return None
        q = tf.rotation
        return tf.translation.z + GRIPPER_REACH * (1 - 2 * (q.x**2 + q.y**2))

    def tilt_lift(self, wx, wy):
        """Vertical fingertip speed (mm/s) that tilting (rad/s) adds; None without a fresh TF."""
        if not wx and not wy:
            return 0.0
        tf = self._fresh_tf("link_base", "link_eef")
        if tf is None:
            return None
        # The arm turns about the TCP saved in its controller, not about the fingertips
        x, y, z = (-o for o in self.robot.offset[:3])
        z += GRIPPER_REACH * 1000
        q = tf.rotation
        arm_x = (
            (1 - 2 * (q.y**2 + q.z**2)) * x
            + 2 * (q.x * q.y - q.w * q.z) * y
            + 2 * (q.x * q.z + q.w * q.y) * z
        )
        arm_y = (
            2 * (q.x * q.y + q.w * q.z) * x
            + (1 - 2 * (q.x**2 + q.z**2)) * y
            + 2 * (q.y * q.z - q.w * q.x) * z
        )
        return wx * arm_y - wy * arm_x

    def limit_descent(self, vz):
        """Slow the descent (mm/s) near min_height; without a height, no descent at all."""
        if vz >= 0:
            return vz
        tip = self.tip_height()
        margin = 0.0 if tip is None else tip - self.get_parameter("min_height").value
        allowed = min(0.0, -BRAKE_GAIN * margin * 1000)
        if allowed > vz:
            self.get_logger().warn(
                f"Descent limited: fingertips at {tip} m", throttle_duration_sec=2.0
            )
        return max(vz, allowed)

    # --- gamepad ----------------------------------------------------------
    def _held(self, name, buttons):
        """Seconds a button has been pressed."""
        if not buttons[name]:
            self.pressed_at.pop(name, None)
            return 0.0
        return time.monotonic() - self.pressed_at.setdefault(name, time.monotonic())

    def _tap(self, name, buttons, last, idle):
        """True when a button is released and nothing else moved the arm meanwhile."""
        if buttons[name]:
            if not idle or not last:
                self.used.add(name)
            elif not last.get(name):
                self.used.discard(name)
        return bool(
            last.get(name) and not buttons[name] and idle and name not in self.used
        )

    # --- demo recorder ----------------------------------------------------
    def ask_recorder(self, name):
        """Does not wait for the reply: saving takes a while and the arm can go on."""
        client, log = self.recorder[name], self.get_logger()
        if self.command is not None:
            log.warn(f"Wait, the recorder is still busy with {self.command[0]}")
        elif not client.service_is_ready():
            log.error(
                "The demo recorder is not running: ./run.sh manipulation --il --xbox"
            )
        elif name == "start" and not self.task:
            log.error("Write the task in the panel first")
        else:
            self.command = name, client.call_async(Trigger.Request())

    def show_reply(self):
        if self.command is None:
            return
        if not self.recorder[self.command[0]].service_is_ready():
            self.command = None  # the recorder closed: its reply will never come
            self.get_logger().error("The demo recorder closed")
            return
        if not self.command[1].done():
            return
        reply, self.command = self.command[1].result(), None
        log = self.get_logger()
        (log.warn if reply.success else log.error)(f"Recorder: {reply.message}")

    def step(self):
        if self.bad_demo:
            reason, self.bad_demo = f"demo dropped, {self.bad_demo}", ""
            if self.active:
                self.deactivate(reason)
        self.show_reply()
        data = self.device.get_data()
        fresh = time.monotonic() - self.robot_time < STALE
        if data is None or not fresh or self.robot.err != 0:
            if self.active:
                self.deactivate(
                    "gamepad lost"
                    if data is None
                    else f"xArm error {self.robot.err}"
                    if fresh
                    else "no robot_states"
                )
            self.last = {}
            return
        buttons, last = data.buttons, self.last
        self.last = buttons
        # Upstream names View START and Menu SELECT
        view, menu = self._held("START", buttons), self._held("SELECT", buttons)
        # Without a previous sample a button already held is not a press
        if last and buttons["LB"] and not last["LB"]:
            self.toggle_gripper()

        idle = not any(data.axes.values()) and not (
            buttons["DPAD_X"] or buttons["DPAD_Y"]
        )
        tap_b = self._tap("B", buttons, last, idle)
        if self._tap("A", buttons, last, idle):
            self.ask_recorder("stop" if self.recording else "start")
        both = buttons["A"] and buttons["B"]
        if both:
            self.used |= {"A", "B"}  # releasing them is not a tap
        else:
            self.used.discard("A+B")
        held = self._held("A+B", {"A+B": both and idle})
        if held >= DISCARD_PRESS and "A+B" not in self.used:
            self.used.add("A+B")  # once per press
            if self.recording:
                self.ask_recorder("discard")

        if view > LONG_PRESS and menu > LONG_PRESS and not self.combo_done:
            self.combo_done = True
            if self.active:
                self.deactivate("View + Menu")
            elif not idle:
                self.get_logger().warn("Release the sticks, triggers and D-pad first")
            else:
                self.activate()
            return
        combo = self.combo_done  # releasing the combo is not a click
        if not buttons["START"] and not buttons["SELECT"]:
            self.combo_done = False
        if not self.active:
            return

        expected = XARM_POSITION_MODE if self.homing else CARTESIAN_VELOCITY_MODE
        if self.robot.mode != expected:
            self.deactivate(f"something else set mode {self.robot.mode}", restore=False)
            return
        if self.homing:
            if not buttons["SELECT"]:  # set_mode stops the arm before switching
                self.homing = False
                if not self._enter_mode(CARTESIAN_VELOCITY_MODE):
                    self.deactivate("could not leave homing")
            return
        if menu > LONG_PRESS and not buttons["START"] and not combo:
            self.go_home()
            return
        if last.get("START") and not buttons["START"] and not combo:
            self.z_sign = -self.z_sign
            self.get_logger().warn(f"Z/yaw {'up' if self.z_sign > 0 else 'down'}")

        if tap_b:
            self.dpad_mode = not self.dpad_mode
            self.get_logger().warn(
                "D-pad mode: D-pad = forward / back / left / right, right stick = up / down"
                if self.dpad_mode
                else "Stick mode"
            )
        if self.dpad_mode:
            speeds = [0.0] * 6
            speeds[0] = -buttons["DPAD_X"] * JOG_SPEED
            speeds[1] = (
                buttons["DPAD_Y"] * JOG_SPEED
            )  # up is -1, forward is the arm's -y
            speeds[2] = self.limit_descent(data.axes["RY"] * MAX_SPEEDS[2])
            self.send_velocity(speeds)
            return

        speeds = list(data.delta)  # MAX_SPEEDS stand in for the max distances
        z_sign = -buttons["DPAD_Y"] or self.z_sign  # D-pad up is -1
        speeds[2] *= z_sign
        # D-pad: slow moves; with a trigger pulled, up / down only picks its direction
        speeds[0] -= buttons["DPAD_X"] * JOG_SPEED  # right is +1, the arm's +x is left
        if not data.axes["Z"] and not data.axes["RZ"]:
            speeds[2] -= buttons["DPAD_Y"] * JOG_SPEED
        speeds[3:] = [math.radians(s) for s in speeds[3:]]
        speeds[5] *= z_sign
        lift = self.tilt_lift(speeds[3], speeds[4])
        if lift is None:  # how much it lowers the fingertips is unknown
            speeds[3] = speeds[4] = lift = 0.0
        # Limits the fingertips, not the TCP: near min_height the arm rises as they tilt down
        speeds[2] = self.limit_descent(speeds[2] + lift) - lift
        self.send_velocity(speeds)


def interrupt(*_):
    raise KeyboardInterrupt


def main():
    # rclpy's own handler would close the context before the arm is stopped
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for name in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(name, interrupt)
    device = XboxTeleopDevice(max_distances=MAX_SPEEDS, direction=DIRECTION)
    device.connect()
    node = XboxTeleop(device)
    node.get_logger().warn("Hold View + Menu to turn teleop on or off")
    try:
        while True:
            end = time.monotonic() + PERIOD
            node.step()
            while (left := end - time.monotonic()) > 0:
                rclpy.spin_once(node, timeout_sec=left)
    except KeyboardInterrupt:
        pass
    finally:
        for name in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(
                name, signal.SIG_IGN
            )  # a second Ctrl+C must not skip the stop
        if node.active:
            node.deactivate("closing")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
