"""Episode format, LeRobot conversion and recorder, without a robot."""

import json
import os
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import cv2
import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "training"))
import to_lerobot  # noqa: E402

from frida_il import episode_io  # noqa: E402


def save(root, state, fixed=True, stamps=None, **meta):
    """One episode with len(state) frames of 7 values (6 joints + gripper)."""
    n, state = len(state), np.asarray(state, dtype=float)
    color = cv2.imencode(".jpg", np.zeros((36, 64, 3), np.uint8))[1].tobytes()
    depth = cv2.imencode(".png", np.full((36, 64), 1234, np.uint16))[1].tobytes()
    return episode_io.save(
        str(root),
        episode_io.next_index(str(root)),
        [np.zeros((18, 32, 3), np.uint8)] * n,
        np.arange(n) / 15 if stamps is None else stamps,
        state[:, :6],
        state[:, 6],
        {
            "kind": "demo",
            "control": "xbox",
            "instruction": "fold",
            "rate": 15.0,
            **meta,
        },
        [(color, depth)] * n if fixed else (),
    )


def select(root, kind="demo", control="xbox"):
    return list(to_lerobot.select(str(root), kind, "fold", 0.5, control))


def moving(n, start=0.0):
    """n frames in which joint 1 moves 0.01 rad per frame, gripper open."""
    state = np.zeros((n, 7))
    state[:, 0] = start + 0.01 * np.arange(n)
    return state


# --- episode format ----------------------------------------------------------
def test_realsense_color_and_raw_depth_are_saved_per_frame(tmp_path):
    path = save(tmp_path, moving(3))
    assert sorted(os.listdir(path + "/fixed")) == [f"{i:06d}.jpg" for i in range(3)]
    depth = cv2.imread(path + "/depth/000002.png", cv2.IMREAD_UNCHANGED)
    assert depth.dtype == np.uint16 and (depth == 1234).all()


def test_zed_only_episode_has_no_realsense_folders(tmp_path):
    path = save(tmp_path, moving(3), fixed=False)
    assert sorted(os.listdir(path)) == ["data.npz", "frames", "meta.json"]


def test_hidden_point_keeps_its_last_position_and_is_marked_unseen():
    points = np.full((3, 2, 2), np.nan, np.float32)
    points[0, 0], points[2, 0] = (0.25, 0.5), (0.75, 0.5)  # the second one never shows
    state = episode_io.points_state(points)
    assert state.dtype == np.float32
    assert state[:, :3].tolist() == [[0.25, 0.5, 1], [0.25, 0.5, 0], [0.75, 0.5, 1]]
    assert (state[:, 3:] == 0).all()


def test_a_failed_image_write_is_an_error_and_leaves_no_episode(tmp_path, monkeypatch):
    monkeypatch.setattr(cv2, "imwrite", lambda *a: False)  # full disk: no exception
    with pytest.raises(OSError):
        save(tmp_path, moving(3))
    assert os.listdir(tmp_path) == []


@pytest.mark.parametrize("content", [b"", b"PK\x03\x04 cut short"])
def test_a_damaged_episode_is_skipped_everywhere(tmp_path, capsys, content):
    save(tmp_path, moving(20))
    path = save(tmp_path, moving(20))
    Path(path, "data.npz").write_bytes(content)
    assert [e["index"] for e in episode_io.list_episodes(str(tmp_path))] == [0]
    assert [e[0] for e in select(tmp_path)] == [0]
    assert "skip 1" in capsys.readouterr().out


# --- conversion --------------------------------------------------------------
def test_long_pause_is_cut_but_the_motion_is_kept():
    state = np.vstack([moving(20), np.repeat(moving(20)[-1:], 60, 0), moving(20, 0.2)])
    keep = to_lerobot.cut_pauses(state, np.arange(len(state)), 15)
    assert len(keep) == 40 + to_lerobot.MARGIN
    assert set(range(20)) | set(range(80, 100)) <= set(keep)


def test_slow_motion_is_not_a_pause():
    state = np.zeros((100, 7))
    state[:, 0] = 0.0005 * np.arange(100)  # under STILL per frame, but it adds up
    keep = to_lerobot.cut_pauses(state, np.arange(100), 15)
    assert len(keep) == 100


def test_the_gripper_gets_a_second_to_close():
    state = np.zeros((60, 7))
    state[10:, 6] = 1
    keep = to_lerobot.cut_pauses(state, np.arange(60), 15)
    assert set(range(10, 26)) <= set(keep) and max(keep) == 25


def test_pauses_are_cut_from_demos_only(tmp_path):
    state = np.vstack([moving(20), np.repeat(moving(20)[-1:], 60, 0), moving(20, 0.2)])
    save(tmp_path, state)
    save(tmp_path, np.repeat(state, 2, 0), kind="replay", source=0)  # at 50%
    (demo,), (replay,) = select(tmp_path), select(tmp_path, "replay")
    assert len(demo[2]) < 50 and len(replay[2]) > 190


def test_hand_and_xbox_demos_do_not_mix(tmp_path, capsys):
    save(tmp_path, moving(20))
    save(tmp_path, moving(20), control="hand")
    path = save(tmp_path, moving(20))  # recorded before "control" was saved
    meta = json.loads(Path(path, "meta.json").read_text())
    del meta["control"]
    Path(path, "meta.json").write_text(json.dumps(meta))
    assert [e[0] for e in select(tmp_path)] == [0]
    assert [e[0] for e in select(tmp_path, control="hand")] == [1, 2]
    assert "skip 1" in capsys.readouterr().out


@pytest.mark.parametrize(
    "stamps",
    [
        np.arange(20) / 10,  # recorded slower than meta says
        np.arange(20) / 15 + (np.arange(20) > 9) * 0.4,  # a hole
    ],
)
def test_uneven_timing_is_skipped(tmp_path, capsys, stamps):
    save(tmp_path, moving(20), stamps=stamps)
    assert select(tmp_path) == []
    assert "skip 0" in capsys.readouterr().out


def test_different_rates_are_refused():
    rows = [(0, None, None, 15.0), (1, None, None, 30.0)]
    with pytest.raises(SystemExit, match="rate"):
        to_lerobot.one_rate(rows)
    assert to_lerobot.one_rate(rows[:1]) == 15


def test_missing_realsense_frames_are_skipped(tmp_path, capsys):
    path = save(tmp_path, moving(20))
    os.remove(path + "/fixed/000019.jpg")
    assert select(tmp_path) == []
    assert "skip 0" in capsys.readouterr().out


def test_mixed_points_are_refused(tmp_path):
    for weights in ("a.pt", "b.pt"):
        path = save(tmp_path, moving(3))
        episode_io.save_points(path, np.zeros((3, 2, 2)), ["p", "q"], weights)
    with pytest.raises(SystemExit, match="add_tshirt_points"):
        to_lerobot.load_points(str(tmp_path), [0, 1])
    points, names = to_lerobot.load_points(str(tmp_path), [0])
    assert names == ["p.x", "p.y", "p.seen", "q.x", "q.y", "q.seen"]
    assert points[0].shape == (3, 6)


# --- recorder ----------------------------------------------------------------
@pytest.fixture
def recorder(tmp_path, monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("xarm_msgs.srv")
    from cv_bridge import CvBridge
    from frida_il.demo_recorder import JOINTS, DemoRecorder
    from sensor_msgs.msg import CameraInfo, JointState

    made = []
    # The tests take their samples back to back
    monkeypatch.setattr(episode_io, "timing_problem", lambda t, rate: "")

    def make(**params):
        args = ["--ros-args", "-p", f"data_dir:={tmp_path}"]
        for name, value in params.items():
            args += ["-p", f"{name}:={str(value).lower()}"]
        rclpy.init(args=args)
        node = DemoRecorder()
        made.append(node)
        bridge = CvBridge()
        node.sent = []  # every request to the arm
        node.refuse = set()  # services that fail

        def fake_call(client, request, timeout=5.0):
            name = client.srv_name.rsplit("/", 1)[-1]
            value = getattr(request, "value", getattr(request, "data", None))
            node.sent.append((name, value))
            if name in node.refuse:
                return None
            if name == "set_mode":
                node.arm(mode=value)
            return SimpleNamespace(ret=0)

        node._call = fake_call
        node.arm = lambda mode=1, err=0: node._on_robot(
            SimpleNamespace(mode=mode, state=2, err=err)
        )
        node.modes = lambda: [v for name, v in node.sent if name == "set_mode"]

        def fresh():
            """New data from every sensor."""
            image = np.zeros((360, 640, 3), np.uint8)
            node._on_image(bridge.cv2_to_imgmsg(image, "bgr8"))
            node._on_fixed(bridge.cv2_to_imgmsg(image, "bgr8"))
            depth = np.full((360, 640), 0.75, np.float32)
            depth[0, 0] = np.nan  # no reading
            node._on_depth(bridge.cv2_to_imgmsg(depth, "32FC1"))
            node._on_info(CameraInfo(k=[float(i) for i in range(9)]))
            node._on_joints(JointState(name=JOINTS, position=[0.1] * 6))

        node.fresh = fresh
        node.fresh(), node.arm(5 if params.get("xbox") else 1)
        return node

    yield make
    for node in made:
        node.destroy_node()
    rclpy.try_shutdown()


def call(handler, **request):
    response = SimpleNamespace(success=False, message="", ret=0)
    return handler(SimpleNamespace(**request), response)


def recording(node):
    assert call(node._set_gripper_service, data=False).success
    reply = call(node._start)
    assert reply.success, reply.message
    node._sample(), node._sample()
    return node


def test_xbox_demo_records_both_cameras_and_the_gripper(recorder, tmp_path):
    node = recording(recorder(xbox=True, realsense=True))
    assert call(node._set_gripper_service, data=True).message == "closed"
    node._sample()
    assert call(node._stop).success
    _, state, meta = episode_io.load(str(tmp_path), 0)
    assert state[:, 6].tolist() == [0, 0, 1]
    assert (meta["kind"], meta["control"]) == ("demo", "xbox")
    assert meta["realsense"] == {"k": list(range(9))}  # for 3D points later
    depth = cv2.imread(f"{tmp_path}/episode_0000/depth/000001.png", -1)
    assert depth[0, 0] == 0 and depth[5, 5] == 750
    assert node.modes() == []  # the arm belongs to the teleop


def test_hand_demo_keeps_the_gripper_through_mode_switches(recorder, tmp_path):
    node = recording(recorder())
    assert node.modes() == [0, 2]
    names = [name for name, _ in node.sent]
    assert names.index("config_tgpio_reset_when_stop") < names.index("set_mode")
    assert ("config_tgpio_reset_when_stop", 0) in node.sent
    assert call(node._stop).success and node.modes() == [0, 2, 0, 1]
    assert episode_io.load(str(tmp_path), 0)[2]["control"] == "hand"
    assert not (tmp_path / "episode_0000/fixed").exists()


def test_the_arm_is_not_freed_if_the_gripper_could_open(recorder):
    node = recorder()
    call(node._set_gripper_service, data=True)
    node.refuse = {"config_tgpio_reset_when_stop"}
    assert not call(node._start).success
    assert 2 not in node.modes() and node.episode is None


def test_the_gripper_bool_is_absolute_and_kept_when_refused(recorder):
    node = recorder()
    assert node.gripper is None  # unknown until the first command
    assert "gripper" in call(node._start).message
    for _ in range(2):
        assert call(node._set_gripper_service, data=True).message == "closed"
    node.refuse = {"set_tgpio_digital"}
    assert not call(node._set_gripper_service, data=False).success
    assert node.gripper == 1


def test_xbox_does_not_start_without_realsense_or_teleop(recorder):
    node = recorder(xbox=True, realsense=True)
    call(node._set_gripper_service, data=False)
    node.arm(mode=1)
    assert "teleop" in call(node._start).message
    node.arm(mode=5)
    node.seen["depth"] -= 5.0
    assert "RealSense" in call(node._start).message
    assert node.episode is None


def test_xbox_session_refuses_what_would_fight_the_teleop(recorder):
    node = recorder(xbox=True, realsense=True)
    assert call(node._replay, data=0).ret == 1
    assert not call(node._manual, data=True).success
    assert node.sent == []


@pytest.mark.parametrize("source", ["zed", "joints", "robot"])
def test_stale_data_drops_the_demo_and_locks_the_arm(recorder, tmp_path, source):
    node = recording(recorder())
    node.seen[source] -= 5.0
    node._sample()
    assert node.episode is None and node.problem
    # Without robot states nothing can be confirmed, so the arm is left alone
    assert node.modes() == ([0, 2] if source == "robot" else [0, 2, 0, 1])
    assert not call(node._stop).success and os.listdir(tmp_path) == []


@pytest.mark.parametrize("arm", [{"mode": 2, "err": 31}, {"mode": 0}])
def test_an_arm_error_or_leaving_teach_mode_drops_the_demo(recorder, arm):
    node = recording(recorder())
    node.arm(**arm)
    node._sample()
    assert node.episode is None and node.problem


def test_turning_the_teleop_off_ends_the_demo_but_keeps_it(recorder, tmp_path):
    node = recording(recorder(xbox=True, realsense=True))
    node.arm(mode=0), node._sample()
    node.arm(mode=5), node._sample()  # back on: no jump is added
    assert call(node._stop).success
    assert len(episode_io.load(str(tmp_path), 0)[1]) == 2


def test_a_failed_save_locks_the_arm_and_can_be_retried(
    recorder, tmp_path, monkeypatch
):
    node = recording(recorder())
    with monkeypatch.context() as broken:
        broken.setattr(cv2, "imwrite", lambda *a: False)
        reply = call(node._stop)
    assert not reply.success and "could not save" in reply.message
    assert node.modes() == [0, 2, 0, 1]
    assert call(node._stop).success
    assert len(episode_io.load(str(tmp_path), 0)[1]) == 2


def test_a_recorder_that_cannot_keep_up_says_so_on_save(recorder, monkeypatch):
    node = recording(recorder())
    monkeypatch.setattr(episode_io, "timing_problem", lambda t, rate: "uneven timing")
    reply = call(node._stop)
    assert not reply.success and "uneven timing" in reply.message
    assert node.episode is None and node.modes() == [0, 2, 0, 1]


def test_the_status_says_how_the_last_save_went(recorder):
    node = recording(recorder(xbox=True, realsense=True))
    published = []
    node.status_pub = SimpleNamespace(publish=lambda m: published.append(m.data))
    call(node._stop), node._publish_status()
    saved = json.loads(published[-1])["saved"]
    assert saved["ok"] and "episode_0000" in saved["text"]


# --- replay ------------------------------------------------------------------
class Arm:
    """Trajectory server that finishes at once."""

    def __init__(self, node):
        self.goals, self.node = [], node

    def wait_for_server(self, timeout_sec):
        return True

    def send_goal_async(self, goal):
        from action_msgs.msg import GoalStatus

        handle = MagicMock(accepted=True)
        handle.get_result_async.return_value.result.return_value = SimpleNamespace(
            status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(error_code=0)
        )
        self.goals.append(handle)
        if len(self.goals) == 2:
            self.node._sample(), self.node._sample()
        return MagicMock(**{"done.return_value": True, "result.return_value": handle})


def replaying(node, root, closes=False):
    state = moving(4)
    state[2:, 6] = closes
    save(root, state, fixed=False)
    node.trajectory = Arm(node)
    return node


def test_replay_is_saved_and_uses_the_converter_speed(recorder, tmp_path):
    node = replaying(recorder(), tmp_path)
    assert node.get_parameter("replay_speed").value == 0.5
    assert call(node._replay, data=0).ret == 0
    assert episode_io.load(str(tmp_path), 1)[2]["kind"] == "replay"


def test_replay_is_dropped_when_the_gripper_fails(recorder, tmp_path):
    node = replaying(recorder(), tmp_path, closes=True)
    grip = node._set_gripper
    node._set_gripper = lambda closed: not closed and grip(closed)
    assert call(node._replay, data=0).ret == 1
    assert node.trajectory.goals[1].cancel_goal_async.called
    assert episode_io.next_index(str(tmp_path)) == 1

    node._set_gripper = lambda closed: False
    node.trajectory.goals.clear()
    assert call(node._replay, data=0).ret == 1
    assert node.trajectory.goals == []  # not even the approach


def test_cancel_works_while_the_arm_goes_back_to_mode_1(recorder, tmp_path):
    node = replaying(recorder(), tmp_path)
    node.arm(mode=2)
    back = node._back_to_moveit

    def cancelled_meanwhile():
        assert call(node._cancel).success
        return back()

    node._back_to_moveit = cancelled_meanwhile
    reply = call(node._replay, data=0)
    assert reply.ret == 1 and reply.message == "replay stopped"
    assert node.trajectory.goals == [] and not node.busy


def test_the_gripper_stays_when_the_trajectory_is_aborted(recorder, tmp_path):
    from action_msgs.msg import GoalStatus

    node = replaying(recorder(), tmp_path, closes=True)
    send = node.trajectory.send_goal_async

    def abort_the_demo(goal):
        future = send(goal)
        if len(node.trajectory.goals) == 2:
            result = future.result().get_result_async.return_value.result.return_value
            result.status = GoalStatus.STATUS_ABORTED
        return future

    node.trajectory.send_goal_async = abort_the_demo
    assert call(node._replay, data=0).ret == 1
    assert [v for name, v in node.sent if name == "set_tgpio_digital"] == [0]
    assert episode_io.next_index(str(tmp_path)) == 1


def test_a_goal_accepted_too_late_is_cancelled(recorder, monkeypatch):
    from rclpy.task import Future

    node = recorder()
    monkeypatch.setattr("frida_il.demo_recorder.GOAL_TIMEOUT", 0.01)
    future, handle = Future(), MagicMock(accepted=True)
    node.trajectory = MagicMock()
    node.trajectory.send_goal_async.return_value = future
    assert not node._send_trajectory([])
    assert not handle.cancel_goal_async.called
    future.set_result(handle)
    assert handle.cancel_goal_async.called


# --- teleop ------------------------------------------------------------------
@pytest.fixture
def xbox_teleop(monkeypatch):
    pytest.importorskip("rclpy")
    pytest.importorskip("uf_teleop_core")
    monkeypatch.syspath_prepend(
        str(PACKAGE.parent / "frida_motion_planning" / "examples")
    )
    import xbox_teleop

    return xbox_teleop


@pytest.fixture
def pad(xbox_teleop):
    """Teleop that is on; press() runs one cycle and returns the speeds sent."""
    import rclpy

    rclpy.init()
    device = MagicMock()
    node = xbox_teleop.XboxTeleop(device)
    node.modes, node.sent = [], []
    node._call = lambda *a: SimpleNamespace(ret=0)
    node._enter_mode = lambda *modes: node.modes.extend(modes) or True
    node.send_velocity = lambda speeds: node.sent.append(list(speeds))
    node.tip_height = lambda: 2.0
    node.active, node.offset = True, [0.0] * 6

    def press(axes=(), delta=(0,) * 6, **buttons):
        names = ("START", "SELECT", "LB", "A", "B", "DPAD_X", "DPAD_Y")
        device.get_data.return_value = SimpleNamespace(
            axes={
                **dict.fromkeys(("X", "Y", "Z", "RX", "RY", "RZ"), 0.0),
                **dict(axes),
            },
            delta=np.array(delta, float),
            buttons={**dict.fromkeys(names, 0), **buttons},
        )
        node._on_robot(SimpleNamespace(mode=5, err=0, offset=node.offset))
        node.step()
        return node.sent[-1] if node.sent else None

    def status(recording="", problem="", instruction="fold"):
        text = {"gripper": 0, "recording": recording, "problem": problem}
        text = json.dumps({**text, "instruction": instruction})
        node._on_recorder(SimpleNamespace(data=text))

    node.asked = []  # recorder services called
    for name, client in node.recorder.items():
        client = node.recorder[name] = MagicMock()
        client.call_async.side_effect = lambda _, name=name: node.asked.append(
            name
        ) or MagicMock(
            **{
                "done.return_value": True,
                "result.return_value": SimpleNamespace(success=True, message=name),
            }
        )
    node.press, node.status = press, status
    press(), node.sent.clear()  # a button held on the first cycle is not a press
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_the_dpad_moves_the_arm_only_while_pressed(pad, xbox_teleop):
    jog = xbox_teleop.JOG_SPEED
    assert pad.press(DPAD_Y=-1) == [0, 0, jog, 0, 0, 0]  # up
    assert pad.press(DPAD_Y=1) == [0, 0, -jog, 0, 0, 0]
    assert pad.press(DPAD_X=1) == [-jog, 0, 0, 0, 0, 0]  # right: link_base +x is left
    assert pad.press() == [0] * 6


def test_the_dpad_does_not_go_below_min_height(pad):
    pad.tip_height = lambda: pad.get_parameter("min_height").value
    assert pad.press(DPAD_Y=1)[2] == 0


def test_with_a_trigger_the_dpad_still_only_picks_its_direction(pad):
    assert pad.press({"Z": 1.0}, (0, 0, 200, 0, 0, 0), DPAD_Y=1)[2] == -200
    turning = pad.press({"RZ": 1.0}, (0, 0, 0, 0, 0, 30), DPAD_Y=1)
    assert turning[2] == 0 and turning[5] < 0


def test_tapping_b_gives_the_dpad_the_plane_and_the_right_stick_the_height(
    pad, xbox_teleop
):
    jog, full = xbox_teleop.JOG_SPEED, xbox_teleop.MAX_SPEEDS[2]
    pad.press(B=1), pad.press()
    assert pad.press(DPAD_Y=-1) == [0, -jog, 0, 0, 0, 0]  # forward: the arm's -y
    assert pad.press(DPAD_Y=1) == [0, jog, 0, 0, 0, 0]
    assert pad.press(DPAD_X=1) == [-jog, 0, 0, 0, 0, 0]
    both = pad.press({"RY": 0.5}, (0, 0, 0, 15, 0, 0), DPAD_X=-1)
    assert both == [jog, 0, full / 2, 0, 0, 0]  # up, without tilting
    assert pad.press({"Y": 1.0}, (0, -200, 0, 0, 0, 0)) == [0] * 6  # left stick off
    pad.tip_height = lambda: pad.get_parameter("min_height").value
    assert pad.press({"RY": -1.0})[2] == 0
    pad.press(B=1), pad.press()
    assert pad.press({"Y": 1.0}, (0, -200, 0, 0, 0, 0))[1] == -200


def test_holding_b_to_tilt_does_not_change_the_mode(pad):
    pad.press(B=1), pad.press({"RY": 1.0}, (0, 0, 0, 0, 30, 0), B=1)
    pad.press(B=1), pad.press()
    assert not pad.dpad_mode


def test_control_stays_on_after_a_demo_unless_its_data_was_bad(pad):
    pad.press(B=1), pad.press()
    pad.status("demo"), pad.press()
    pad.status(""), pad.press()
    assert pad.active and pad.dpad_mode and pad.modes == []
    pad.status("demo"), pad.press()
    pad.status("", problem="no ZED images"), pad.press()
    assert not pad.active and pad.modes == [0, 1]
    pad.active = True  # turned on again: the old problem does not count
    pad.status("", problem="no ZED images"), pad.press()
    assert pad.active


def test_tapping_a_starts_and_saves(pad):
    pad.status("")
    pad.press(A=1), pad.press()
    assert pad.asked == ["start"]
    pad.status("demo")
    pad.press(A=1), pad.press()
    assert pad.asked == ["start", "stop"]


def test_a_can_save_after_control_was_turned_off(pad):
    pad.status("demo")
    pad.active = False
    pad.press(A=1), pad.press()
    assert pad.asked == ["stop"]


def test_a_does_not_record_without_a_task(pad):
    pad.status("", instruction=" ")
    pad.press(A=1), pad.press()
    assert pad.asked == []


def test_holding_a_and_b_discards_once_and_does_nothing_else(
    pad, xbox_teleop, monkeypatch
):
    monkeypatch.setattr(xbox_teleop, "DISCARD_PRESS", 0.05)
    pad.status("demo")
    pad.press(A=1), pad.press(A=1, B=1)
    time.sleep(0.06)
    pad.press(A=1, B=1), pad.press(A=1, B=1), pad.press(B=1), pad.press()
    assert pad.asked == ["discard"] and not pad.dpad_mode
    pad.press(A=1, B=1), pad.press(A=1), pad.press()  # too short
    assert pad.asked == ["discard"]
    pad.status("")
    pad.press(A=1, B=1)
    time.sleep(0.06)
    pad.press(A=1, B=1), pad.press()
    assert pad.asked == ["discard"]  # nothing to discard


def test_holding_a_before_tilting_does_not_touch_the_demo(
    pad, xbox_teleop, monkeypatch
):
    monkeypatch.setattr(xbox_teleop, "DISCARD_PRESS", 0.05)
    pad.status("demo")
    pad.press(A=1)
    time.sleep(0.06)
    pad.press(A=1), pad.press({"RY": 1.0}, (0, 0, 0, 30, 0, 0), A=1)
    pad.press(A=1), pad.press()
    assert pad.asked == []


@pytest.mark.parametrize("tcp", [0.0, 100.0, 170.0])  # mm from the flange
def test_tilting_does_not_lower_the_fingertips_under_min_height(pad, tcp):
    half = np.radians(120) / 2  # gripper 60 degrees from straight down
    rotation = SimpleNamespace(x=np.sin(half), y=0.0, z=0.0, w=np.cos(half))
    pad._fresh_tf = lambda *frames: SimpleNamespace(rotation=rotation)
    pad.offset = [0.0, 0.0, tcp, 0.0, 0.0, 0.0]
    limit = pad.get_parameter("min_height").value
    drop = np.radians(30) * (170 - tcp) * np.sin(np.radians(120))  # of the tips, mm/s
    down, up = (0, 0, 0, 30, 0, 0), (0, 0, 0, -30, 0, 0)
    tilt = {"RY": 1.0}
    assert pad.press(tilt, down)[2] == pytest.approx(0)  # far above: as asked
    pad.tip_height = lambda: limit
    assert pad.press(tilt, down)[2] == pytest.approx(drop)
    assert pad.press(tilt, up)[2] == pytest.approx(0)


def test_no_tilt_without_a_tf(pad):
    pad._fresh_tf = lambda *frames: None
    assert pad.press({"RY": 1.0}, (0, 0, 0, 30, 30, 10))[3:5] == [0, 0]


def test_a_waits_for_the_previous_command(pad):
    pad.status("demo")
    pad.press(A=1), pad.press()
    pad.command[1].done.return_value = False  # still saving
    pad.press(A=1), pad.press()
    assert pad.asked == ["stop"]
    assert (
        pad.press({"Y": 1.0}, (0, -200, 0, 0, 0, 0))[1] == -200
    )  # the arm still moves


def test_a_works_again_after_the_recorder_closed_mid_command(pad):
    pad.status("demo")
    pad.press(A=1), pad.press()
    pad.command = "stop", MagicMock(**{"done.return_value": False})
    pad.recorder["stop"].service_is_ready.return_value = False
    pad.press()
    assert pad.command is None


def test_lb_goes_through_the_recorder_and_follows_its_state(recorder, xbox_teleop):
    from rclpy.executors import MultiThreadedExecutor

    node = recorder(xbox=True)
    executor = MultiThreadedExecutor(2)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    teleop = xbox_teleop.XboxTeleop(MagicMock())
    try:
        assert teleop.recorder_gripper.wait_for_service(timeout_sec=10.0)
        teleop.toggle_gripper()
        assert node.gripper == 1 and teleop.closed == 1
        node._set_gripper(0)  # opened from the panel
        teleop._wait(lambda: teleop.closed == 0, 5.0)
        teleop.toggle_gripper()
        assert node.gripper == 1
    finally:
        teleop.destroy_node()
        executor.shutdown()
        time.sleep(0.1)
