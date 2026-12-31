#!/usr/bin/env python3
"""Records xArm demos for imitation learning: ZED frames + joints + gripper at a fixed rate.

/il/start   teach mode (mode 2) and start an episode     /il/stop     save it, back to mode 1
/il/discard drop the running episode, back to mode 1      /il/gripper  data true: close, false: open
/il/replay  (data = demo index, -1 = last) replays it in mode 1 and records the clean ZED view
/il/cancel  stop a running replay                         /il/manual   free or lock the arm without recording
/il/status  JSON at 5 Hz for il_ui.py
"""

import functools
import json
import threading
import time

import cv2
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from cv_bridge import CvBridge
from frida_constants.manipulation_constants import (
    XARM_ROBOT_STATES_TOPIC,
    XARM_SET_DIGITAL_TGPIO_SERVICE,
    XARM_SETMODE_SERVICE,
    XARM_SETSTATE_SERVICE,
)
from frida_constants.vision_constants import CAMERA_TOPIC
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from xarm_msgs.msg import RobotMsg
from xarm_msgs.srv import SetDigitalIO, SetInt16

from frida_il import episode_io

JOINTS = [f"joint{i}" for i in range(1, 7)]
TEACH_MODE = 2  # xArm manual mode: the arm is moved by hand
MOVEIT_MODE = 1
GRIPPER_IO = 1  # tool digital output of the gripper (0 open, 1 closed)
READY_STATES = (0, 2)  # robot_states values of an idle arm
CONTROLLER_RESTART = 1.0  # s, same as MODE1_MIN_WAIT in pick_and_place
STALE = 0.5  # s without a new image or joints before the episode is dropped
ROBOT_STALE = 1.0  # s, robot_states only comes at 5 Hz
APPROACH_SPEED = 0.3  # rad/s of the joint farthest from the replay start


def exclusive(handler):
    """One arm command at a time: a second one is refused instead of interleaving mode changes."""

    @functools.wraps(handler)
    def wrapped(self, request, response):
        if not self.command.acquire(blocking=False):
            response.message = "busy with another command"
            if hasattr(response, "ret"):
                response.ret = 1
            return response
        try:
            return handler(self, request, response)
        finally:
            self.command.release()

    return wrapped


class DemoRecorder(Node):
    def __init__(self):
        super().__init__("demo_recorder")
        group = ReentrantCallbackGroup()
        self.root = self.declare_parameter("data_dir", "/workspace/src/il_data").value
        self.rate = self.declare_parameter("rate", 15.0).value
        # Width kept at the camera aspect; training pads to its own size
        self.width = self.declare_parameter("image_width", 320).value
        # False in sim: there is no arm to push by hand, the demo comes from another source
        self.teach_mode = self.declare_parameter("teach_mode", True).value
        self.declare_parameter("instruction", "")  # task text saved with each demo
        # Read at each replay; same default as --speed in to_lerobot.py
        self.declare_parameter("replay_speed", 0.5)
        controller = self.declare_parameter(
            "trajectory_action", "/xarm6_traj_controller/follow_joint_trajectory"
        ).value

        # 150 Hz from the driver; /joint_states is only 10 Hz and would repeat values
        joint_topic = self.declare_parameter("joint_topic", "/xarm/joint_states").value

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.image = None
        self.joints = {}
        self.robot = None  # latest RobotMsg
        self.image_at = self.joints_at = self.robot_at = float("-inf")
        self.command = threading.Lock()  # held by the running arm command
        self.cancelled = False  # /il/cancel asked the running replay to stop
        self.gripper = 0  # last commanded state: 0 open, 1 closed
        self.episode = None  # dict of lists while recording
        self.aborted = ""  # why the last episode was dropped on its own
        self.busy = False  # a replay is running
        self._goal = None  # handle of the running trajectory goal

        self.create_subscription(
            Image, CAMERA_TOPIC, self._on_image, 1, callback_group=group
        )
        self.create_subscription(
            JointState, joint_topic, self._on_joints, 10, callback_group=group
        )
        self.create_subscription(
            RobotMsg, XARM_ROBOT_STATES_TOPIC, self._on_robot, 10, callback_group=group
        )
        self.set_mode = self.create_client(
            SetInt16, XARM_SETMODE_SERVICE, callback_group=group
        )
        self.set_state = self.create_client(
            SetInt16, XARM_SETSTATE_SERVICE, callback_group=group
        )
        self.tgpio_reset = self.create_client(
            SetInt16, "/xarm/config_tgpio_reset_when_stop", callback_group=group
        )
        self.gripper_io = self.create_client(
            SetDigitalIO, XARM_SET_DIGITAL_TGPIO_SERVICE, callback_group=group
        )
        self.trajectory = ActionClient(
            self, FollowJointTrajectory, controller, callback_group=group
        )
        for name, handler in (
            ("/il/start", self._start),
            ("/il/stop", self._stop),
            ("/il/discard", self._discard),
            ("/il/cancel", self._cancel),
        ):
            self.create_service(Trigger, name, handler, callback_group=group)
        self.create_service(SetInt16, "/il/replay", self._replay, callback_group=group)
        self.create_service(SetBool, "/il/manual", self._manual, callback_group=group)
        self.create_service(
            SetBool, "/il/gripper", self._move_gripper, callback_group=group
        )
        self.status_pub = self.create_publisher(String, "/il/status", 1)
        self.create_timer(1.0 / self.rate, self._sample, callback_group=group)
        self.create_timer(0.2, self._publish_status, callback_group=group)
        self.get_logger().info(
            f"Demo recorder ready: {CAMERA_TOPIC} at {self.rate} Hz -> {self.root}"
            f" (teach mode {'on' if self.teach_mode else 'off'})"
        )

    # --- inputs ---------------------------------------------------------
    def _on_image(self, msg: Image):
        self.image, self.image_at = msg, self._now()

    def _on_joints(self, msg: JointState):
        with self.lock:
            self.joints.update(zip(msg.name, msg.position))
            if JOINTS[0] in msg.name:
                self.joints_at = self._now()

    def _on_robot(self, msg: RobotMsg):
        self.robot, self.robot_at = msg, self._now()

    @property
    def robot_mode(self):
        return self.robot.mode if self.robot is not None else None

    def _publish_status(self):
        episode, robot = self.episode, self.robot
        with self.lock:
            joints = [self.joints.get(j) for j in JOINTS]
        status = {
            "recording": episode["kind"] if episode else "",
            "frames": len(episode["frames"]) if episode else 0,
            "rate": self.rate,
            "replaying": self.busy,
            "aborted": self.aborted,
            "mode": robot.mode if robot else None,
            "state": robot.state if robot else None,
            "err": robot.err if robot else None,
            "gripper": self.gripper,
            "joints": joints,
            "teach_mode": self.teach_mode,
            "instruction": self.get_parameter("instruction").value,
        }
        self.status_pub.publish(String(data=json.dumps(status)))

    def _problem(self, mode: int | None = None) -> str:
        """Why an episode cannot be recorded now, "" if it can."""
        now, robot = self._now(), self.robot
        if now - self.image_at > STALE:
            return "no new camera images"
        if now - self.joints_at > STALE:
            return "no new joint states"
        if robot is not None and robot.err != 0:
            return f"xArm error {robot.err}"
        if self.teach_mode and now - self.robot_at > ROBOT_STALE:
            return "no new xArm state"
        if self.teach_mode and mode is not None and robot.mode != mode:
            return f"the arm left mode {mode}"
        return ""

    def _abort(self, episode, reason: str):
        """Drops a broken episode. A demo leaves the arm as it is: someone is holding it."""
        with self.lock:
            if self.episode is not episode:
                return
            self.episode, self.aborted = None, reason
        self.get_logger().error(f"{episode['kind']} dropped: {reason}")
        if episode["kind"] == "replay":
            self._stop_replay()

    def _sample(self):
        """One row per tick: the latest frame, joints and commanded gripper."""
        episode = self.episode
        if episode is None:
            return
        problem = self._problem(
            TEACH_MODE if episode["kind"] == "demo" else MOVEIT_MODE
        )
        if problem:
            self._abort(episode, problem)
            return
        image = self.image
        frame = self.bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
        height = round(frame.shape[0] * self.width / frame.shape[1])
        frame = cv2.resize(frame, (self.width, height), interpolation=cv2.INTER_AREA)
        with self.lock:
            # stop/discard may have swapped the episode out while the frame was converted
            if self.episode is not episode or not all(j in self.joints for j in JOINTS):
                return
            episode["frames"].append(frame)
            episode["stamps"].append(self._now())
            episode["joints"].append([self.joints[j] for j in JOINTS])
            episode["gripper"].append(self.gripper)

    # --- clock: sim time in the sim, wall time on the robot ---------------
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _wait(self, done, seconds: float) -> bool:
        """Polls done() for up to `seconds` on the node clock, with a 10x wall backstop for a stalled clock."""
        seconds = float(seconds)  # a numpy float32 rounds the epoch time to 128 s
        end, wall_end = self._now() + seconds, time.monotonic() + 10.0 * seconds + 5.0
        while not done():
            if self._now() >= end or time.monotonic() >= wall_end:
                return False
            time.sleep(0.005)
        return True

    # --- xArm helpers ---------------------------------------------------
    def _call(self, client, request, timeout: float = 5.0):
        """Blocking call from a service callback (the executor serves the reply on another thread)."""
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(f"{client.srv_name} unavailable")
            return None
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        return future.result() if future.done() else None

    def _xarm_mode(self, mode: int) -> bool:
        """set_mode then set_state(0), as the pick pipeline does."""
        ok = True
        for client, value in ((self.set_mode, mode), (self.set_state, 0)):
            reply = self._call(client, SetInt16.Request(data=value))
            ok = ok and reply is not None and reply.ret == 0
        # Trust the mode the arm reports, not only the service reply
        ok = ok and self._wait(lambda: self.robot_mode == mode, 2.0)
        if not ok:
            self.get_logger().error(f"could not switch the xArm to mode {mode}")
        return ok

    def _keep_gripper(self):
        """Mode switches and arm stops reset the tool IO, opening the gripper, unless this is off."""
        reply = self._call(self.tgpio_reset, SetInt16.Request(data=0))
        if reply is None or reply.ret != 0:
            self.get_logger().warn(
                "tool IO reset still on, the gripper may open on its own"
            )

    def _to_teach(self) -> bool:
        """Mode 0 then 2: straight from mode 1 the arm ends up in mode 0."""
        if self.robot_mode == TEACH_MODE:
            return True
        self._keep_gripper()
        if self._xarm_mode(0) and self._xarm_mode(TEACH_MODE):
            return True
        self._back_to_moveit()  # do not leave the arm half way
        return False

    def _back_to_moveit(self) -> bool:
        """Mode 0 then 1 so the trajectory controller and MoveIt take the arm again."""
        if not self.teach_mode:
            return True
        self._keep_gripper()
        if not (self._xarm_mode(0) and self._xarm_mode(MOVEIT_MODE)):
            return False
        # A goal sent before the controller is back is rejected or aborted
        self._wait(lambda: False, CONTROLLER_RESTART)
        self._wait(lambda: self.robot.state in READY_STATES, 2.0)
        return self.robot_mode == MOVEIT_MODE

    def _set_gripper(self, closed: int) -> bool:
        request = SetDigitalIO.Request(ionum=GRIPPER_IO, value=int(closed))
        reply = self._call(self.gripper_io, request)
        if reply is None or reply.ret != 0:
            return False
        self.gripper = int(closed)
        return True

    # --- recording ------------------------------------------------------
    def _begin(self, kind: str, instruction: str, source: int = -1):
        self.episode = {
            "kind": kind,
            "source": source,
            "instruction": instruction,
            "frames": [],
            "stamps": [],
            "joints": [],
            "gripper": [],
        }

    def _finish(self) -> tuple[bool, str]:
        """Saves the running episode: (saved, message). Never raises, the arm must still go back to mode 1."""
        with self.lock:
            episode, self.episode = self.episode, None
        if episode is None:
            return False, f"not saved: {self.aborted}"
        if len(episode["frames"]) < 2:
            return False, "too short, not saved"
        try:
            path = episode_io.save(
                self.root,
                episode_io.next_index(self.root),
                episode["frames"],
                episode["stamps"],
                episode["joints"],
                episode["gripper"],
                {
                    "kind": episode["kind"],
                    "source": episode["source"],
                    "instruction": episode["instruction"],
                    "rate": self.rate,
                    "joints": JOINTS,
                    "camera": CAMERA_TOPIC,
                },
            )
        except Exception as error:
            self.get_logger().error(f"could not save the {episode['kind']}: {error}")
            return False, f"NOT SAVED: {error}"
        return True, f"saved {len(episode['frames'])} frames to {path}"

    @exclusive
    def _start(self, request, response):
        if self.episode is not None or self.busy:
            response.success, response.message = False, "already recording"
            return response
        problem = self._problem()
        if problem:
            response.success, response.message = False, problem
            return response
        if self.teach_mode and not self._to_teach():
            response.success, response.message = False, "could not enter teach mode"
            return response
        self.aborted = ""
        self._begin("demo", self.get_parameter("instruction").value)
        response.success = True
        response.message = (
            f"recording demo ({'teach mode' if self.teach_mode else 'no teach mode'})"
        )
        self.get_logger().info(response.message)
        return response

    @exclusive
    def _stop(self, request, response):
        if self.episode is None or self.busy:
            response.success, response.message = False, "not recording a demo"
            return response
        saved, message = self._finish()
        restored = self._back_to_moveit()
        response.success = saved and restored
        response.message = message + ("" if restored else "; ARM NOT BACK IN MODE 1")
        self.get_logger().info(response.message)
        return response

    @exclusive
    def _discard(self, request, response):
        if self.busy:
            response.success, response.message = False, "replay running"
            return response
        self.episode = None
        response.success = self._back_to_moveit()
        response.message = "discarded" + (
            "" if response.success else "; ARM NOT BACK IN MODE 1"
        )
        return response

    @exclusive
    def _manual(self, request, response):
        """data true: free the arm to be moved by hand; false: lock it where it is."""
        if self.episode is not None or not self.teach_mode:
            response.message = (
                "stop the recording first" if self.episode else "teach mode is off"
            )
            return response
        response.success = self._to_teach() if request.data else self._back_to_moveit()
        response.message = (
            ("arm free" if request.data else "arm locked")
            if (response.success)
            else "the xArm refused the mode change"
        )
        return response

    def _cancel(self, request, response):
        """Not exclusive: it has to get through while the replay holds the arm."""
        if not self.busy:
            response.message = "no replay running"
            return response
        self._stop_replay()
        response.success, response.message = True, "stopping the replay"
        self.get_logger().warn(response.message)
        return response

    def _stop_replay(self):
        self.cancelled = True
        if self._goal is not None:
            self._goal.cancel_goal_async()

    def _move_gripper(self, request, response):
        """data true: close, false: open."""
        if self.busy:
            response.message = "replay running"
            return response
        response.success = self._set_gripper(request.data)
        response.message = (
            ("closed" if request.data else "open")
            if response.success
            else "the gripper did not answer"
        )
        return response

    # --- replay ---------------------------------------------------------
    def _send_trajectory(self, points, timeout: float) -> bool:
        if not self.trajectory.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("trajectory action unavailable")
            return False
        goal = FollowJointTrajectory.Goal(
            trajectory=JointTrajectory(joint_names=JOINTS, points=points)
        )
        future = self.trajectory.send_goal_async(goal)
        end = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        if not future.done():
            # It may still be accepted later, when nobody is watching the arm
            future.add_done_callback(self._cancel_late)
            self.get_logger().error("no answer to the trajectory, cancelled")
            return False
        if not future.result().accepted:
            self.get_logger().error("trajectory rejected")
            return False
        self._goal = future.result()
        if self.cancelled:  # /il/cancel came before there was a goal to cancel
            self._goal.cancel_goal_async()
        return True

    @staticmethod
    def _cancel_late(future):
        if future.result() is not None and future.result().accepted:
            future.result().cancel_goal_async()

    def _wait_goal(self, timeout: float) -> bool:
        result = self._goal.get_result_async()
        if not self._wait(result.done, timeout):
            self._goal.cancel_goal_async()  # never leave the arm moving after giving up
            self.get_logger().error("trajectory timed out, cancelled")
            return False
        outcome = result.result()
        return (
            outcome.status == GoalStatus.STATUS_SUCCEEDED
            and outcome.result.error_code == 0
        )

    @staticmethod
    def _point(positions, seconds: float) -> JointTrajectoryPoint:
        return JointTrajectoryPoint(
            positions=[float(p) for p in positions],
            time_from_start=Duration(
                sec=int(seconds), nanosec=int((seconds % 1.0) * 1e9)
            ),
        )

    @exclusive
    def _replay(self, request, response):
        if self.episode is not None or self.busy:
            response.ret, response.message = 1, "busy"
            return response
        index = episode_io.last_index(self.root) if request.data < 0 else request.data
        try:
            t, state, meta = episode_io.load(self.root, index)
        except episode_io.UNREADABLE as error:
            response.ret, response.message = 1, f"cannot read episode {index}: {error}"
            return response
        if meta.get("kind") != "demo":
            response.ret, response.message = 1, f"episode {index} is not a demo"
            return response
        problem = self._problem()
        if problem:
            response.ret, response.message = 1, problem
            return response
        self.aborted = ""
        # Before the mode switch, so /il/cancel already works during it
        self.cancelled, self._goal, self.busy = False, None, True
        try:
            if (
                self.teach_mode
                and self.robot_mode != MOVEIT_MODE
                and not self._back_to_moveit()
            ):
                response.ret, response.message = 1, "ARM NOT BACK IN MODE 1"
                return response
            if self.teach_mode:
                self._keep_gripper()
            response.ret, response.message = self._run_replay(index, t, state, meta)
        finally:
            self.busy = False
            self.episode = None
        self.get_logger().info(response.message)
        return response

    def _run_replay(self, index, t, state, meta):
        """Approach the first pose, then stream the demo while recording a clean episode."""
        problem = self._problem(MOVEIT_MODE)
        if self.cancelled or problem:
            return 1, "replay stopped" if self.cancelled else problem
        with self.lock:
            current = [self.joints.get(j) for j in JOINTS]
        speed = self.get_parameter("replay_speed").value
        # Without the real pose the approach time, and so its speed, would be wrong
        if None in current or not 0.0 < speed <= 1.0:
            return 1, "no joint states, or replay_speed outside (0, 1]"
        start = [float(p) for p in state[0, :6]]
        approach = max(
            1.0, max(abs(a - b) for a, b in zip(start, current)) / APPROACH_SPEED
        )
        if not self._set_gripper(int(state[0, 6])):
            return 1, "the gripper did not answer"
        if not (
            self._send_trajectory([self._point(start, approach)], approach)
            and self._wait_goal(approach + 10.0)
        ):
            return 1, (
                "replay stopped" if self.cancelled else "could not reach the demo start"
            )

        times = t / speed
        # The controller needs strictly increasing times
        keep = [k for k in range(1, len(state)) if times[k] > times[k - 1]]
        points = [self._point(state[k, :6], times[k]) for k in keep]
        self._begin("replay", meta.get("instruction", ""), index)
        if not self._send_trajectory(points, times[-1]):
            self.episode = None
            return 1, self.aborted or "replay trajectory rejected"
        # Gripper changes at their recorded times while the arm moves
        began, gripper_ok = self._now(), True
        result = self._goal.get_result_async()

        def stopped() -> bool:
            failed = (
                result.done() and result.result().status != GoalStatus.STATUS_SUCCEEDED
            )
            return self.cancelled or failed

        for k in range(1, len(state)):
            if state[k, 6] != state[k - 1, 6]:
                # If the arm stopped before its time, leave the gripper as it is
                if self._wait(stopped, began + times[k] - self._now()):
                    break
                gripper_ok = self._set_gripper(int(state[k, 6]))
                if not gripper_ok:
                    self._stop_replay()
                    break
        ok = self._wait_goal(times[-1] + 10.0)
        # A partial replay, or one whose gripper failed, is not training data
        if not gripper_ok:
            return 1, "replay stopped, the gripper did not answer"
        if self.aborted:
            return 1, f"replay stopped, {self.aborted}"
        if not ok:
            return (
                1,
                "replay stopped" if self.cancelled else f"replay of {index} failed",
            )
        saved, message = self._finish()
        return (0 if saved else 1), f"replay of {index}: {message}"


def main(args=None):
    rclpy.init(args=args)
    node = DemoRecorder()
    executor = MultiThreadedExecutor(6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
