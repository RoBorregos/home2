#!/usr/bin/env python3
"""Records xArm demos for imitation learning: ZED frames + joints + gripper at a fixed rate.

/il/start   teach mode (mode 2) and start an episode     /il/stop     save it, back to mode 1
/il/discard drop the running episode, back to mode 1      /il/gripper  data true: close, false: open
/il/replay  (data = demo index, -1 = last) replays it in mode 1 and records the clean ZED view
/il/cancel  stop a running replay                         /il/manual   free or lock the arm without recording
/il/status  JSON at 5 Hz for il_ui.py
xbox:=true  the arm belongs to xbox_teleop.py: no mode changes here, and its LB button calls /il/gripper
"""

import functools
import json
import threading
import time

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from cv_bridge import CvBridge
from frida_constants.manipulation_constants import (
    CARTESIAN_VELOCITY_MODE,
    GRIPPER_IO,
    MOVEIT_MODE,
    XARM_ROBOT_STATES_TOPIC,
    XARM_SET_DIGITAL_TGPIO_SERVICE,
    XARM_SETMODE_SERVICE,
    XARM_SETSTATE_SERVICE,
    XARM_TEACH_MODE,
    XARM_TGPIO_RESET_SERVICE,
)
from frida_constants.vision_constants import (
    CAMERA_TOPIC,
    REALSENSE_CAMERA_INFO_TOPIC,
    REALSENSE_CAMERA_TOPIC,
    REALSENSE_DEPTH_IMAGE_TOPIC,
)
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from xarm_msgs.msg import RobotMsg
from xarm_msgs.srv import SetDigitalIO, SetInt16

from frida_il import episode_io

JOINTS = [f"joint{i}" for i in range(1, 7)]
READY_STATES = (0, 2)  # robot_states values of an idle arm
CONTROLLER_RESTART = 1.0  # s, same as MODE1_MIN_WAIT in pick_and_place
APPROACH_SPEED = 0.3  # rad/s of the joint farthest from the replay start
GOAL_TIMEOUT = 5.0  # s the controller gets to accept a trajectory
STALE = 0.5  # s without images or joints before the demo is dropped
ROBOT_STALE = 1.0  # s, robot_states only comes at 5 Hz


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
        self.xbox = self.declare_parameter("xbox", False).value
        self.teach_mode = self.teach_mode and not self.xbox
        self.control = "xbox" if self.xbox else "hand" if self.teach_mode else "none"
        self.realsense = self.declare_parameter("realsense", False).value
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
        self.fixed = self.depth = self.info = None  # latest RealSense messages
        self.seen = {}  # source -> when its last message came
        self.joints = {}
        self.robot = None  # latest RobotMsg
        self.command = threading.Lock()  # held by the running arm command
        self.cancelled = False  # /il/cancel asked the running replay to stop
        # Last commanded state: 0 open, 1 closed, None = unknown until the first command
        self.gripper = None if self.control != "none" else 0
        self.problem = ""  # why the last episode was dropped
        self.saved = None  # how the last /il/stop went, for the panel
        self.episode = None  # dict of lists while recording
        self.busy = False  # a replay is running
        self._goal = None  # handle of the running trajectory goal

        self.create_subscription(
            Image, CAMERA_TOPIC, self._on_image, 1, callback_group=group
        )
        if self.realsense:
            for kind, topic, handler in (
                (Image, REALSENSE_CAMERA_TOPIC, self._on_fixed),
                (Image, REALSENSE_DEPTH_IMAGE_TOPIC, self._on_depth),
                (CameraInfo, REALSENSE_CAMERA_INFO_TOPIC, self._on_info),
            ):
                self.create_subscription(kind, topic, handler, 1, callback_group=group)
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
            SetInt16, XARM_TGPIO_RESET_SERVICE, callback_group=group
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
            SetBool, "/il/gripper", self._set_gripper_service, callback_group=group
        )
        self.status_pub = self.create_publisher(String, "/il/status", 1)
        # Its own group: two samples at once could store their frames out of order
        self.create_timer(
            1.0 / self.rate,
            self._sample,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.create_timer(0.2, self._publish_status, callback_group=group)
        self.get_logger().info(
            f"Demo recorder ready: {CAMERA_TOPIC} at {self.rate} Hz -> {self.root}"
            f" (teach mode {'on' if self.teach_mode else 'off'})"
        )

    # --- inputs ---------------------------------------------------------
    def _on_image(self, msg: Image):
        self.image, self.seen["zed"] = msg, self._now()

    def _on_fixed(self, msg: Image):
        self.fixed, self.seen["fixed"] = msg, self._now()

    def _on_depth(self, msg: Image):
        self.depth, self.seen["depth"] = msg, self._now()

    def _on_info(self, msg: CameraInfo):
        self.info = msg

    def _live(self, *sources: str, limit: float = STALE) -> bool:
        now = self._now()
        return all(now - self.seen.get(s, -1e9) < limit for s in sources)

    def _realsense_live(self) -> bool:
        return self.info is not None and self._live("fixed", "depth")

    def _data_problem(self) -> str:
        """Why recording now would store wrong data, '' if it would not."""
        if not self._live("zed"):
            return "no ZED images"
        if self.realsense and not self._realsense_live():
            return "no RealSense images"
        if not self._live("joints"):
            return "no joint states"
        if self.control != "none" and not self._live("robot", limit=ROBOT_STALE):
            return "no xArm state"
        if self.robot is not None and self.robot.err != 0:
            return f"xArm error {self.robot.err}"
        return ""

    def _on_joints(self, msg: JointState):
        with self.lock:
            self.joints.update(zip(msg.name, msg.position))
            if all(j in self.joints for j in JOINTS):
                self.seen["joints"] = self._now()

    def _on_robot(self, msg: RobotMsg):
        self.robot, self.seen["robot"] = msg, self._now()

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
            "mode": robot.mode if robot else None,
            "state": robot.state if robot else None,
            "err": robot.err if robot else None,
            "gripper": self.gripper,
            "joints": joints,
            "teach_mode": self.teach_mode,
            "xbox": self.xbox,
            "ended": bool(episode and episode["ended"]),
            "problem": self.problem,
            "saved": self.saved,
            "realsense": self._realsense_live() if self.realsense else None,
            "instruction": self.get_parameter("instruction").value,
        }
        self.status_pub.publish(String(data=json.dumps(status)))

    def _sample(self):
        """One row per tick: the latest frames, joints and commanded gripper."""
        episode = self.episode
        if episode is None or episode["ended"]:
            return
        problem = self._data_problem()
        if not problem and self.xbox and self.robot_mode != CARTESIAN_VELOCITY_MODE:
            # Teleop turned off: what came before is a good demo
            episode["ended"] = True
            return
        if not problem and self.control != "none":
            expected = MOVEIT_MODE if self.busy else XARM_TEACH_MODE
            if not self.xbox and self.robot_mode != expected:
                problem = f"the arm left mode {expected}"
        if problem:
            self._drop(episode, problem)
            return
        with self.lock:  # one instant: encoding takes long enough for the arm to move
            image, realsense = self.image, (self.fixed, self.depth)
            joints = [self.joints[j] for j in JOINTS]
            gripper, stamp = self.gripper, self._now()
        frame = self.bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
        height = round(frame.shape[0] * self.width / frame.shape[1])
        frame = cv2.resize(frame, (self.width, height), interpolation=cv2.INTER_AREA)
        fixed = self._encode_realsense(*realsense) if self.realsense else None
        with self.lock:
            # stop/discard may have swapped the episode out while the frame was converted
            if self.episode is not episode:
                return
            episode["frames"].append(frame)
            episode["stamps"].append(stamp)
            episode["joints"].append(joints)
            episode["gripper"].append(gripper)
            if fixed:
                episode["fixed"].append(fixed)

    def _drop(self, episode, problem: str):
        """Bad data is not saved; the arm is stopped (replay) or locked (teach mode)."""
        with self.lock:
            if self.episode is not episode:
                return
            self.episode, self.problem = None, problem
        self.get_logger().error(f"episode dropped: {problem}")
        if self.busy:
            self._stop_motion()
        # After an error or without its state the arm is the operator's to recover
        elif (
            self.teach_mode
            and self._live("robot", limit=ROBOT_STALE)
            and self.robot.err == 0
            and self.command.acquire(timeout=5.0)
        ):
            try:
                self._back_to_moveit()
            finally:
                self.command.release()

    def _encode_realsense(self, color: Image, depth: Image) -> tuple[bytes, bytes]:
        """Latest color as JPEG and depth as a 16-bit PNG in mm (0 = no reading), so a long demo fits in memory."""
        color = self.bridge.imgmsg_to_cv2(color, desired_encoding="bgr8")
        depth = np.nan_to_num(
            self.bridge.imgmsg_to_cv2(depth) * 1000, posinf=0, neginf=0
        )
        depth = depth.clip(0, 65535).round().astype(np.uint16)
        return tuple(
            cv2.imencode(kind, image)[1].tobytes()
            for kind, image in ((".jpg", color), (".png", depth))
        )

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

    def _keep_gripper(self) -> bool:
        """Mode switches and arm stops reset the tool IO, opening the gripper, unless this is off."""
        reply = self._call(self.tgpio_reset, SetInt16.Request(data=0))
        if reply is None or reply.ret != 0:
            self.get_logger().error("the gripper may open during mode switches")
            return False
        return True

    def _to_teach(self) -> bool:
        """Mode 0 then 2: straight from mode 1 the arm ends up in mode 0."""
        if self.robot_mode == XARM_TEACH_MODE:
            return True
        if not self._keep_gripper():
            return False
        if self._xarm_mode(0) and self._xarm_mode(XARM_TEACH_MODE):
            return True
        self._back_to_moveit()  # do not leave the arm half way
        return False

    def _back_to_moveit(self) -> bool:
        """Mode 0 then 1 so the trajectory controller and MoveIt take the arm again."""
        if not self.teach_mode:
            return True
        self._keep_gripper()  # locking the arm matters more: go on if it fails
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
    def _begin(self, kind: str, source: int = -1):
        self.problem = ""
        self.episode = {
            "kind": kind,
            "source": source,
            "instruction": self.get_parameter("instruction").value,
            "frames": [],
            "stamps": [],
            "joints": [],
            "gripper": [],
            "fixed": [],
            "ended": False,  # no more frames, waiting to be saved or discarded
        }

    def _finish(self) -> tuple[str, str]:
        """Saves the running episode; returns (folder or '', what went wrong or '')."""
        with self.lock:
            episode, self.episode = self.episode, None
        if episode is None or len(episode["frames"]) < 2:
            return "", self.problem or "too short, not saved"
        try:
            path = self._save(episode)
        except Exception as error:  # whatever it is, the arm still has to be locked
            self.get_logger().error(f"could not save: {error}")
            episode["ended"], self.episode = True, episode  # /il/stop can try again
            return "", f"could not save: {error}"
        uneven = episode_io.timing_problem(episode["stamps"], self.rate)
        if uneven:  # say it now, not after recording every demo
            return path, f"saved to {path}, but to_lerobot.py will skip it: {uneven}"
        return path, ""

    def _save(self, episode: dict) -> str:
        return episode_io.save(
            self.root,
            episode_io.next_index(self.root),
            episode["frames"],
            episode["stamps"],
            episode["joints"],
            episode["gripper"],
            {
                "kind": episode["kind"],
                "control": self.control,
                "source": episode["source"],
                "instruction": episode["instruction"],
                "rate": self.rate,
                "joints": JOINTS,
                "camera": CAMERA_TOPIC,
                "realsense": {"k": self.info.k.tolist()} if self.realsense else None,
            },
            episode["fixed"],
        )

    @exclusive
    def _start(self, request, response):
        if self.episode is not None or self.busy:
            response.success, response.message = False, "already recording"
            return response
        problem = self._data_problem()
        if not problem and self.gripper is None:
            problem = "open or close the gripper first, its state is unknown"
        if not problem and self.xbox and self.robot_mode != CARTESIAN_VELOCITY_MODE:
            problem = "turn the Xbox teleop on first (View + Menu)"
        if problem:
            response.success, response.message = False, problem
            return response
        if self.teach_mode and not self._to_teach():
            response.success, response.message = False, "could not enter teach mode"
            return response
        self._begin("demo")
        response.success = True
        response.message = f"recording demo (control: {self.control})"
        self.get_logger().info(response.message)
        return response

    @exclusive
    def _stop(self, request, response):
        if self.episode is None or self.busy:
            response.success = False
            response.message = self.problem or "not recording a demo"
            return response
        frames = len(self.episode["frames"])
        path, error = self._finish()
        restored = self._back_to_moveit()
        response.success = not error and restored
        response.message = (error or f"saved {frames} frames to {path}") + (
            "" if restored else "; ARM NOT BACK IN MODE 1"
        )
        self.saved = {"ok": response.success, "text": response.message}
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
        self._stop_motion()
        response.success, response.message = True, "stopping the replay"
        self.get_logger().warn(response.message)
        return response

    def _stop_motion(self):
        self.cancelled = True
        if self._goal is not None:
            self._goal.cancel_goal_async()

    def _set_gripper_service(self, request, response):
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
    def _send_trajectory(self, points) -> bool:
        if not self.trajectory.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("trajectory action unavailable")
            return False
        goal = FollowJointTrajectory.Goal(
            trajectory=JointTrajectory(joint_names=JOINTS, points=points)
        )
        future = self.trajectory.send_goal_async(goal)
        end = time.monotonic() + GOAL_TIMEOUT
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        if not future.done():
            # The controller may still accept it later and move the arm
            future.add_done_callback(
                lambda f: f.result().accepted and f.result().cancel_goal_async()
            )
            self.get_logger().error("no answer to the trajectory")
            return False
        if not future.result().accepted:
            self.get_logger().error("trajectory rejected")
            return False
        self._goal = future.result()
        if self.cancelled:  # /il/cancel came before there was a goal to cancel
            self._goal.cancel_goal_async()
        return True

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
        if self.xbox:
            response.ret, response.message = 1, "the Xbox teleop has the arm"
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
        problem = self._data_problem()
        if problem:
            response.ret, response.message = 1, problem
            return response
        # Before the mode switch, so /il/cancel already works during it
        self.cancelled, self._goal, self.busy = False, None, True
        self.problem = ""
        try:
            if self.robot_mode not in (None, MOVEIT_MODE) and not (
                self.teach_mode and self._back_to_moveit()
            ):
                response.ret, response.message = 1, "ARM NOT IN MODE 1"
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
        problem = self._data_problem()  # the mode switch took a while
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
            self._send_trajectory([self._point(start, approach)])
            and self._wait_goal(approach + 10.0)
        ):
            return 1, (
                "replay stopped" if self.cancelled else "could not reach the demo start"
            )

        times = t / speed
        # The controller needs strictly increasing times
        keep = [k for k in range(1, len(state)) if times[k] > times[k - 1]]
        points = [self._point(state[k, :6], times[k]) for k in keep]
        self._begin("replay", index)
        self.episode["instruction"] = meta.get("instruction", "")
        if not self._send_trajectory(points):
            self.episode = None
            return 1, self.problem or "replay trajectory rejected"
        # Gripper changes at their recorded times while the arm moves
        began, result = self._now(), self._goal.get_result_async()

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
                if not self._set_gripper(int(state[k, 6])):
                    self.problem = "the gripper did not answer"
                    self._stop_motion()
                    break
        ok = self._wait_goal(times[-1] + 10.0)
        if not ok or self.problem:  # a partial replay is not training data
            stopped = (
                "replay stopped" if self.cancelled else f"replay of {index} failed"
            )
            return 1, self.problem or stopped
        path, error = self._finish()
        return (1, error) if error else (0, f"replayed {index} -> {path}")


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
