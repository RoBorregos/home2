"""Subtasks that combine several areas (vision, manipulation, navigation, hri)."""

import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from tf2_geometry_msgs import do_transform_point  # noqa: F401 (registers transform type)

from frida_constants.manipulation_constants import GRIPPER_GRASP_STATE_TOPIC
from frida_constants.vision_constants import (
    CAMERA_FRAME,
    CAMERA_INFO_TOPIC,
    CAMERA_TOPIC,
    DETECTIONS_IMAGE_TOPIC,
)
from frida_interfaces.msg import GripperGraspState
from task_manager.utils.colored_logger import CLog
from task_manager.utils.detection_view import (
    a,
    draw_boxes,
    project_box,
    spoken,
    to_msg,
    to_rgb,
    unique_detections,
)
from task_manager.utils.grasp_confirmation import count_by_class, picked_ok
from task_manager.utils.shelf_pick_logic import MIN_REACHABLE_SHELF_Z
from task_manager.utils.status import Status

PERCEPTION_VIEW_TOPIC = "/task_manager/perception_view"
SHELF_LEVEL_TOL_M = 0.15
VIEW_REPUBLISH_S = 0.5
# Target area on a board: free space above it, across the cabinet in front of the robot
SPOT_HEIGHT_M = 0.25
SHELF_HALF_WIDTH_M = 0.35
SHELF_DEPTH_M = 0.7  # fallback distance to the shelf when nothing on it was detected
PLURALS = {
    "dish": "dishes",
    "food": "food",
    "fruit": "fruit",
    "cleaning_supply": "cleaning supplies",
}


class CompositeTasks:
    """Reusable multi-area subtasks; every call composes mockable area primitives."""

    def __init__(self, node, vision, nav, manipulation, hri, tf_buffer=None):
        self.node = node
        self.vision = vision
        self.nav = nav
        self.manipulation = manipulation
        self.hri = hri
        self.tf_buffer = tf_buffer
        self._rooms: dict[str, str] = {}
        # Manipulation's SCAN_SHELF of the shelf in front: [(height, objects)], lowest first
        self._shelf: list[tuple[float, list[str]]] | None = None
        self.gripper_has_object = False
        # The grasp bit is trusted only once the gripper sensor has published
        self.grasp_sensor = False
        node.create_subscription(GripperGraspState, GRIPPER_GRASP_STATE_TOPIC, self._gripper_cb, 10)
        self._view_pub = node.create_publisher(Image, PERCEPTION_VIEW_TOPIC, 1)
        # The display subscribes only after the topic switch, so the view is re-sent until cleared
        self._view_msg = None
        node.create_timer(VIEW_REPUBLISH_S, self._republish_view)
        self._camera_info = None

    def enable_tf(self):
        """Start the TF listener; call early so the buffer is filled before the first lookup."""
        if self.tf_buffer is None:
            self.tf_buffer = Buffer()
            self._tf_listener = TransformListener(self.tf_buffer, self.node)

    def _gripper_cb(self, msg):
        self.gripper_has_object = msg.object_detected
        self.grasp_sensor = True

    def wait(self, seconds: float):
        """Sleep while keeping the node's callbacks alive."""
        end = self.node.get_clock().now() + Duration(seconds=seconds)
        while self.node.get_clock().now() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def now_s(self) -> float:
        return self.node.get_clock().now().nanoseconds / 1e9

    # ── Navigation ──

    def room_of(self, place: str) -> str:
        """Room that holds a map sublocation, from the active map's areas."""
        if not self._rooms:
            _, areas = self.nav.retrieve_areas()
            if isinstance(areas, dict):
                # A sublocation in several rooms (e.g. trashbin) resolves to the first one
                for room, subs in areas.items():
                    for sub in subs:
                        self._rooms.setdefault(sub, room)
        return self._rooms.get(place, "")

    def navigate_and_dock(
        self,
        place: str,
        dock: bool = True,
        say: bool = True,
        offset: float = 0.0,
        room: str = "",
    ) -> Status:
        """Tuck the arm, drive to a map sublocation and dock to its surface.

        With room and an empty place it goes to the room's safe place.
        """
        self.manipulation.move_to_position("nav_pose")
        self._shelf = None  # the scan only holds while the base stays put
        if say:
            self.hri.say(f"Now I will go to the {(place or room).replace('_', ' ')}.", wait=False)
        # TODO(navigation): resolve the room from the sublocation inside move_to_location
        status, _ = self.nav.move_to_location(room or self.room_of(place), place)
        if status != Status.EXECUTION_SUCCESS:
            CLog.nav(self.node, "FAIL", f"Could not reach {place or room}.", level="error")
            return status
        if dock:
            # TODO(navigation): table_docker picks a safe stand-off per surface on its own
            self.nav.dock_table(offset=offset)
        return Status.EXECUTION_SUCCESS

    def shelf_scan(self, rescan: bool = False):
        """[(height, objects seen)] of the shelf in front, lowest first; scanned once per stop."""
        if self._shelf is None or rescan:
            status, levels = self.manipulation.scan_shelf()
            self._shelf = levels if status == Status.EXECUTION_SUCCESS and levels else None
            if self._shelf is None:
                CLog.manip(self.node, "SHELF", "Shelf scan failed.", level="error")
        return self._shelf

    # ── Perception helpers ──

    def detection_point(self, detection):
        """base_link (x, y, z) of a detection, or None on TF failure."""
        self.enable_tf()
        try:
            stamped = PointStamped()
            stamped.header.frame_id = CAMERA_FRAME
            stamped.header.stamp = rclpy.time.Time().to_msg()
            stamped.point.x = float(detection.px)
            stamped.point.y = float(detection.py)
            stamped.point.z = float(detection.pz)
            p = self.tf_buffer.transform(stamped, "base_link", timeout=Duration(seconds=1.0))
            return (p.point.x, p.point.y, p.point.z)
        except TransformException as e:
            CLog.vision(self.node, "TF", f"Transform failed: {e}", level="warn")
        except Exception as e:
            CLog.vision(self.node, "TF", f"Error converting point: {e}", level="error")
        return None

    def detect_on_surface(self, view_pose: str = "table_stare"):
        """Aim the camera at the surface in front and detect objects."""
        self.manipulation.move_to_position(view_pose)
        return self.vision.detect_objects()

    def table_counts(self) -> dict:
        """Detections per class at the current view."""
        _, dets = self.vision.detect_objects()
        return count_by_class([d.classname for d in (dets or [])])

    def announce_objects(self, names):
        """Say each object name; every announced instance scores recognize points."""
        for name in names:
            if name and name != "unknown":
                self.hri.say(f"I see {a(name)}.")

    # ── Showing perception on the display ──

    def _next_msg(self, msg_type, topic: str, timeout: float):
        got = []
        sub = self.node.create_subscription(msg_type, topic, got.append, qos_profile_sensor_data)
        end = time.monotonic() + timeout
        while not got and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_subscription(sub)
        return got[0] if got else None

    def snapshot_frame(self, timeout: float = 1.5):
        """Next camera frame as RGB, or None; take it right after detecting so the boxes match."""
        if self.vision.mock_data:
            return None
        msg = self._next_msg(Image, CAMERA_TOPIC, timeout)
        if msg is None:
            CLog.vision(self.node, "VIEW", "No camera frame to freeze.", level="warn")
            return None
        return to_rgb(msg)

    def shelf_spot(self, height: float, top: float, depth: float):
        """Normalized image box of the free space above a board, or None without intrinsics/TF."""
        if self._camera_info is None:
            self._camera_info = self._next_msg(CameraInfo, CAMERA_INFO_TOPIC, 1.0)
        info = self._camera_info
        if info is None:
            return None
        self.enable_tf()
        corners = []
        for y in (-SHELF_HALF_WIDTH_M, SHELF_HALF_WIDTH_M):
            for z in (height + 0.02, top - 0.02):
                stamped = PointStamped()
                stamped.header.frame_id = "base_link"
                stamped.point.x, stamped.point.y, stamped.point.z = float(depth), y, float(z)
                try:
                    p = self.tf_buffer.transform(
                        stamped, CAMERA_FRAME, timeout=Duration(seconds=1.0)
                    )
                except Exception as e:
                    CLog.vision(self.node, "VIEW", f"No shelf spot: {e}", level="warn")
                    return None
                corners.append((p.point.x, p.point.y, p.point.z))
        return project_box(corners, list(info.k), (info.width, info.height))

    def _show(self, rgb, boxes=(), caption="", spot=None):
        self._view_msg = to_msg(draw_boxes(rgb, list(boxes), caption, spot))
        self._view_pub.publish(self._view_msg)

    def _republish_view(self):
        if self._view_msg is not None:
            self._view_pub.publish(self._view_msg)

    def _hide_view(self):
        self._view_msg = None
        self.hri.publish_display_topic(DETECTIONS_IMAGE_TOPIC)

    def show_objects(self, detections, frame, budget_s: float = 40.0, referee_wait_s: float = 3.0):
        """Frozen frame with one box per "I see a X"; past the budget the rest are only named."""
        dets = unique_detections(detections)
        if not dets:
            return []
        # Budget covers the referee prompt too: the limit is for the whole sequence
        start = time.monotonic()
        if frame is not None:
            # Switch first so the display is subscribed before the first box goes out
            self._show(frame)
            self.hri.publish_display_topic(PERCEPTION_VIEW_TOPIC)
            if referee_wait_s > 0:
                # Never blocks: no answer within the wait just moves on
                self.hri.confirm(
                    "Referee, please look at my screen. Are you ready?",
                    retries=1,
                    wait_between_retries=referee_wait_s,
                )
        for i, det in enumerate(dets):
            if time.monotonic() - start > budget_s:
                rest = ", ".join(a(d.classname) for d in dets[i:])
                self.hri.say(f"I also see {rest}.")
                break
            seen = f"I see {a(det.classname)}"
            if frame is not None:
                box = (det.x1, det.y1, det.x2, det.y2, spoken(det.classname))
                self._show(frame, [box], f"{i + 1}/{len(dets)}  {seen}")
            self.hri.say(f"{seen}.")
        if frame is not None:
            self._hide_view()
        CLog.vision(
            self.node, "VIEW", f"Announced {len(dets)} objects in {time.monotonic() - start:.1f}s."
        )
        return [d.classname for d in dets]

    def explain_shelf(
        self, name: str, level: int, height: float, shelf_objects: list[str], top=None
    ):
        """Say why the object goes on this level; shade the level and box its same-kind neighbors.
        `top` is the next board up, if any."""
        category = self.hri.deterministic_categorization(name)
        group = PLURALS.get(category, f"{category}s").replace("_", " ")
        same = [
            o
            for o in shelf_objects
            if o != name and self.hri.deterministic_categorization(o) == category
        ]
        # No neighbors of its kind yet: still say why this level
        reason = (
            f", next to the other {group}" if same else f", where there is room for the {group}"
        )
        start = time.monotonic()
        boxes = []
        frame = None
        spot = None
        if not self.vision.mock_data:
            _, dets = self.vision.detect_objects(timeout=2.0)
            frame = self.snapshot_frame()
            depths, other_depths = [], []
            for d in dets or []:
                point = self.detection_point(d)
                if point is None:
                    continue
                # Boxes on other boards would point at the wrong level
                if abs(point[2] - height) > SHELF_LEVEL_TOL_M:
                    other_depths.append(point[0])
                    continue
                depths.append(point[0])
                if (
                    d.classname != name
                    and self.hri.deterministic_categorization(d.classname) == category
                ):
                    boxes.append((d.x1, d.y1, d.x2, d.y2, spoken(d.classname)))
            if frame is not None:
                # Objects on the cabinet tell how far it is; this board's first
                near = depths or other_depths
                depth = sorted(near)[len(near) // 2] if near else SHELF_DEPTH_M
                ceiling = min(top, height + SPOT_HEIGHT_M) if top else height + SPOT_HEIGHT_M
                area = self.shelf_spot(height, ceiling, depth)
                if area is not None:
                    spot = (*area, f"{spoken(name)} goes here")
        if frame is not None:
            caption = f"{spoken(name)} -> shelf {level}" + (f" (with the {group})" if same else "")
            self._show(frame, boxes, caption, spot)
            self.hri.publish_display_topic(PERCEPTION_VIEW_TOPIC)
        self.hri.say(f"The {spoken(name)} goes on shelf {level}{reason}.", wait=False)
        CLog.vision(self.node, "VIEW", f"Shelf view for {name} in {time.monotonic() - start:.1f}s.")
        return frame is not None

    # ── Gripper ──

    def ensure_gripper_empty(self, held_name, attempts=2, use_grasp_detector=False) -> Status:
        """Place whatever is held at the current spot so a new pick never drops it."""
        if not held_name:
            return Status.EXECUTION_SUCCESS
        if use_grasp_detector and self.grasp_sensor and not self.gripper_has_object:
            CLog.manip(self.node, "PICK", "Grasp bit reports empty gripper.")
            return Status.EXECUTION_SUCCESS
        CLog.manip(self.node, "PICK", f"Still holding {held_name}; placing it here.", level="warn")
        self.hri.say("First I will put down the object I am holding.", wait=False)
        for _ in range(attempts):
            if self.manipulation.place() == Status.EXECUTION_SUCCESS:
                return Status.EXECUTION_SUCCESS
            self.wait(1.0)
        CLog.manip(self.node, "PICK", f"Could not put down {held_name}.", level="error")
        return Status.EXECUTION_ERROR

    def _grasp_holds(self, use_grasp_detector: bool) -> bool:
        if not (use_grasp_detector and self.grasp_sensor):
            return True
        rclpy.spin_once(self.node, timeout_sec=0.5)
        if not self.gripper_has_object:
            self.hri.say("I did not grasp the object.", wait=False)
        return self.gripper_has_object

    # ── Pick ──

    def pick_confirmed(
        self,
        name: str,
        attempts: int = 2,
        vision_confirm: bool = True,
        use_grasp_detector: bool = False,
        scan_environment: bool = False,
        view_pose: str = "table_stare",
    ) -> Status:
        """Pick from a surface; optionally check the grasp bit and re-detect the target is gone."""
        target = name.lower()
        for attempt in range(1, attempts + 1):
            self.manipulation.move_to_position(view_pose)
            before = self.table_counts() if vision_confirm else {}
            status = self.manipulation.pick_object(name, scan_environment=scan_environment)
            if status == Status.EXECUTION_SUCCESS and not self._grasp_holds(use_grasp_detector):
                status = Status.EXECUTION_ERROR
            if status == Status.EXECUTION_SUCCESS and before.get(target, 0) > 0:
                self.manipulation.move_to_position(view_pose)
                if not picked_ok(before, self.table_counts(), target):
                    CLog.manip(self.node, "PICK", f"{name} still on the table.", level="warn")
                    status = Status.EXECUTION_ERROR
            if status == Status.EXECUTION_SUCCESS:
                return status
            CLog.manip(self.node, "PICK", f"Pick {name} failed {attempt}/{attempts}.", level="warn")
        return Status.EXECUTION_ERROR

    def pick_from_shelf(
        self,
        name: str,
        attempts: int = 2,
        vision_confirm: bool = True,
        use_grasp_detector: bool = False,
        say_name: str = "",
    ) -> Status:
        """Pick from the scanned shelf; manipulation finds the level, faces it and backs out."""
        shelf = self.shelf_scan()
        if shelf is None:
            return Status.EXECUTION_ERROR
        target = name.lower()
        seen = [[o.lower() for o in objs] for _, objs in shelf]
        hint = next((i + 1 for i, objs in enumerate(seen) if target in objs), 0)
        self.announce_objects([name])
        if say_name:
            self.hri.say(f"I will pick the {say_name}.", wait=False)
        for attempt in range(1, attempts + 1):
            before = self._shelf or shelf
            status = self.manipulation.pick_object(name, from_shelf=True, shelf_level=hint)
            level = self.manipulation.last_shelf_level
            if status == Status.EXECUTION_SUCCESS and not self._grasp_holds(use_grasp_detector):
                status = Status.EXECUTION_ERROR
            if status == Status.EXECUTION_SUCCESS and vision_confirm and 0 < level <= len(before):
                was = count_by_class(before[level - 1][1])
                # Vision can only confirm a target that was seen before the pick
                if was.get(target, 0) > 0:
                    # A held object is closer than the camera's minimum depth, so a rescan skips it
                    rescan = self.shelf_scan(rescan=True)
                    if rescan and level <= len(rescan):
                        now = count_by_class(rescan[level - 1][1])
                        if not picked_ok(was, now, target):
                            # Retrying opens the gripper, which would drop an object that may be held
                            CLog.manip(
                                self.node, "PICK", f"{name} grasp unconfirmed.", level="warn"
                            )
                            return Status.EXECUTION_ERROR
            if status == Status.EXECUTION_SUCCESS:
                return status
            CLog.manip(self.node, "PICK", f"Shelf pick {name} failed {attempt}/{attempts}.")
            # Manipulation drops its scan once the base shifts; retry on a fresh one
            if attempt < attempts and self.shelf_scan(rescan=True) is None:
                break
        return Status.EXECUTION_ERROR

    # ── Shelves ──

    def place_on_shelf_near_similar(self, name: str, attempts: int = 2) -> Status:
        """Place on the shelf in front, next to objects of the same category."""
        shelf = self.shelf_scan()
        if shelf is None:
            return Status.EXECUTION_ERROR
        shelves = {i: list(objs) for i, (_, objs) in enumerate(shelf)}
        status, _, to_add, _ = self.hri.categorize_objects([name], shelves)
        idx = None
        if status == Status.EXECUTION_SUCCESS:
            idx = next((int(i) for i, names in to_add.items() if name in names), None)
        # The right level is still announced; unreachable ones give way to the nearest reachable
        order = [i for i, (h, _) in enumerate(shelf) if h >= MIN_REACHABLE_SHELF_Z]
        shown = False
        if idx is not None and idx < len(shelf):
            top = shelf[idx + 1][0] if idx + 1 < len(shelf) else None
            shown = self.explain_shelf(name, idx + 1, shelf[idx][0], shelf[idx][1], top)
            order.sort(key=lambda i: abs(shelf[i][0] - shelf[idx][0]))
        status = self._place_on_levels(name, shelf, [shelf[i][0] for i in order], attempts)
        if shown:
            self._hide_view()
        return status

    def _place_on_levels(self, name: str, shelf, targets: list[float], attempts: int) -> Status:
        """Try each board height in order until a place succeeds."""
        rescanned = False
        for height in targets:
            for attempt in range(1, attempts + 1):
                # Match by height: a rescan can renumber the boards
                cur = self._shelf or shelf
                level = min(range(len(cur)), key=lambda j: abs(cur[j][0] - height))
                if self.manipulation.place_on_shelf(level=level + 1) == Status.EXECUTION_SUCCESS:
                    cur[level][1].append(name)
                    return Status.EXECUTION_SUCCESS
                CLog.manip(self.node, "PLACE", f"Shelf {level + 1} failed {attempt}/{attempts}.")
                # Manipulation drops its scan once the base shifts; one fresh scan per place
                if not rescanned:
                    rescanned = True
                    if self.shelf_scan(rescan=True) is None:
                        return Status.EXECUTION_ERROR
        return Status.EXECUTION_ERROR

    # ── People ──

    def find_person_by_gesture(
        self, gestures, timeout: float, pans=(0,), wake_keyword: str = "", room: str = ""
    ) -> tuple:
        """Sweep the camera until someone makes one of the gestures: (Status, map point).

        Asks once for a raised hand, sooner if wake_keyword is heard. With room, people seen in
        another room are ignored. The point is None if vision is mocked.
        """
        self.manipulation.move_to_position("front_stare")
        self.hri.keywords_heard.clear()
        end = self.now_s() + timeout
        asked = False
        while self.now_s() < end:
            for pan in pans:
                self.manipulation.pan_to(pan)
                for gesture in gestures:
                    status, _ = self.vision.count_by_gesture(gesture)
                    if status == Status.EXECUTION_SUCCESS:
                        point = self._nearest_map_point(self.vision.last_person_points, room)
                        if point is not None:
                            return status, point
                if self.vision.mock_data:
                    return Status.EXECUTION_SUCCESS, None
                if not asked and wake_keyword and wake_keyword in self.hri.keywords_heard:
                    asked = True
                    self.hri.say("I heard you. Please raise your hand so I can find you.")
                if self.now_s() >= end:
                    break
            if not asked:
                asked = True
                self.hri.say("If you need help, please raise your hand.")
        return Status.TARGET_NOT_FOUND, None

    def _nearest_map_point(self, points, room: str = ""):
        """Nearest point that converts to the map frame; call before the camera moves.

        With room, points that fall in another room are skipped.
        """
        for p in sorted(points, key=lambda p: p.point.x**2 + p.point.y**2 + p.point.z**2):
            point = self.nav.to_map_point(p)
            if point is not None and not self._in_another_room(point, room):
                return point
        return None

    def _in_another_room(self, point, room: str) -> bool:
        """True only when navigation knows the point's room and it is not the given one."""
        if not room or self.nav.mock_data:
            return False
        _, found = self.nav.get_area_for_point(point)
        return found.get("area", "") not in ("", room)

    def approach_person(self, point, standoff: float = 1.0, attempts: int = 2) -> Status:
        """Drive to standoff meters from a person and look at them; a None point only looks."""
        self.manipulation.move_to_position("nav_pose")
        status = Status.EXECUTION_SUCCESS
        for attempt in range(1, attempts + 1):
            if point is None:
                break
            status, _ = self.nav.approach_point(point, standoff=standoff)
            if status == Status.EXECUTION_SUCCESS:
                break
            CLog.nav(self.node, "FAIL", f"Approach failed {attempt}/{attempts}.", level="warn")
        self.manipulation.move_to_position("front_stare")
        return status

    def start_conversation(self, name: str, greeting: str) -> Status:
        """Look at the person in front, greet them and save their face as name."""
        self.vision.activate_face_recognition()
        self.manipulation.follow_face(True)
        self.hri.say(greeting)
        # The face node saves the largest face, so the person must be right in front
        if self.vision.save_face_name(name) != Status.EXECUTION_SUCCESS:
            CLog.vision(self.node, "FACE", f"Could not save the face of {name}.", level="warn")
        return Status.EXECUTION_SUCCESS

    def hear_speaker(self, timeout: float, silence_time: float = 1.0, hotwords: str = "") -> tuple:
        """Listen for one sentence and tell who said it: (Status, text, face name or None)."""
        end = self.now_s() + timeout
        text = ""
        # The echo of the robot's last words can end a hear early, before the person speaks
        while not text and self.now_s() < end:
            _, text, _ = self.hri.hear(
                hotwords=hotwords, silence_time=silence_time, start_silence_time=timeout
            )
        if not text:
            return Status.TARGET_NOT_FOUND, "", None
        # The face node publishes the name of whoever moved their lips last
        _, name = (None, None) if self.vision.mock_data else self.vision.get_person_name()
        return Status.EXECUTION_SUCCESS, text, name

    def end_conversation(self, farewell: str = "") -> Status:
        """Say goodbye and stop looking at the person."""
        if farewell:
            self.hri.say(farewell)
        self.manipulation.follow_face(False)
        self.vision.deactivate_face_recognition()
        return Status.EXECUTION_SUCCESS
