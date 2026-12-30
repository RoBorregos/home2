"""GenerateFold: the T-shirt outline that vision segments -> the two points of one fold.

Hosted by grasp_generator, which already owns the depth image, intrinsics and TF.
"""

import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from frida_constants.manipulation_constants import (
    GENERATE_FOLD_SERVICE,
    ZED_DEPTH_SCALE,
)
from frida_constants.vision_constants import CAMERA_TOPIC, SEGMENT_OBJECTS_SERVICE
from frida_interfaces.srv import GenerateFold, SegmentObjects
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from tf2_ros import TransformException

from perception_3d.fold_geometry import STEPS, FoldNotFound, fold_points

BASE_FRAME = "base_link"
DEBUG_IMAGE_TOPIC = "/manipulation/fold_points"
FRESH_FRAME_TIMEOUT = 2.0  # s to wait for a frame newer than the request
SEGMENT_TIMEOUT = 20.0  # s, the first call loads the model
# A shirt, flat or folded, covers this much of the table (m2)
MIN_AREA, MAX_AREA = 0.03, 0.65
# Share of the outline on the image border from which the shirt is cut off
MAX_CUT = 0.05


class FoldService:
    """Serves GenerateFold on ``node`` with depth frames from ``fresh_depth``."""

    def __init__(self, node, tf_buffer, callback_group, fresh_depth, intrinsics):
        self._node = node
        self._tf_buffer = tf_buffer
        self._group = callback_group
        self._fresh_depth = fresh_depth  # (timeout) -> (image, frame_id) or None
        self._intrinsics = intrinsics  # () -> object with fx, fy, cx, cy, or None
        self._bridge = CvBridge()
        self._directions = {}  # step -> the way its fold moved, for the step after
        self._busy = threading.Lock()
        self._segment_client = node.create_client(
            SegmentObjects, SEGMENT_OBJECTS_SERVICE, callback_group=callback_group
        )
        # Latched, so a viewer opened later still shows the last points
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._debug_pub = node.create_publisher(Image, DEBUG_IMAGE_TOPIC, latched)
        node.create_service(
            GenerateFold,
            GENERATE_FOLD_SERVICE,
            self._generate_cb,
            callback_group=callback_group,
        )

    def _generate_cb(self, request, response):
        if not self._busy.acquire(blocking=False):
            return self._fail(response, "busy: another request is running")
        try:
            return self._generate(request.step, response)
        except (FoldNotFound, TransformException) as why:
            return self._fail(response, f"fold {request.step}: {why}")
        except Exception as error:  # noqa: BLE001 - a service must always answer
            self._node.get_logger().error(f"generate_fold failed: {error!r}")
            return self._fail(response, f"internal error: {error}")
        finally:
            self._busy.release()

    def _generate(self, step: int, response):
        if not 1 <= step <= STEPS:
            raise FoldNotFound(f"the steps are 1 to {STEPS}")
        if step == 1:
            self._directions.clear()  # a new shirt
        k = self._intrinsics()
        image = self._fresh_image()
        depth = self._fresh_depth(FRESH_FRAME_TIMEOUT)
        if k is None or image is None or depth is None:
            raise FoldNotFound("no camera image, depth or intrinsics")
        depth, frame_id = depth
        rotation, camera = self._camera_pose(frame_id)
        matrix = np.array([[k.fx, 0.0, k.cx], [0.0, k.fy, k.cy], [0.0, 0.0, 1.0]])

        frame = self._bridge.imgmsg_to_cv2(image, "bgr8").copy()
        pixels = self._shirt_outline(image, depth, matrix)
        cv2.polylines(frame, [np.int32(pixels)], True, (0, 255, 255), 2)
        try:
            border = np.array(depth.shape[::-1]) - 2
            if ((pixels <= 1) | (pixels >= border)).any(axis=1).mean() > MAX_CUT:
                raise FoldNotFound("the shirt leaves the camera image")
            # Every outline point lies on the table: one height for all of them
            points = _deproject(pixels, depth, matrix) @ rotation.T + camera
            table_z = float(np.nanmedian(points[:, 2]))
            rays = _rays(pixels, matrix) @ rotation.T
            reach = (table_z - camera[2]) / rays[:, 2]
            outline = camera[:2] + rays[:, :2] * reach[:, None]
            a, b = fold_points(outline, step, self._directions.get(step - 1))
            ends = np.array([[*a, table_z], [*b, table_z]]) - camera
            ends = ends @ rotation @ matrix.T
            _draw(frame, *np.int32(np.round(ends[:, :2] / ends[:, 2:])).tolist())
        finally:
            # Also when it fails: the outline shows why
            self._debug_pub.publish(self._bridge.cv2_to_imgmsg(frame, "bgr8"))
        self._directions[step] = (b - a) / np.linalg.norm(b - a)

        response.grasp = PointStamped()
        response.release = PoseStamped()
        for msg, (x, y) in (
            (response.grasp.point, a),
            (response.release.pose.position, b),
        ):
            msg.x, msg.y, msg.z = float(x), float(y), table_z
        response.release.pose.orientation.w = 1.0
        for msg in (response.grasp, response.release):
            msg.header.frame_id = BASE_FRAME
        response.success = True
        response.message = (
            f"fold {step}: ({a[0]:.3f}, {a[1]:.3f}) -> ({b[0]:.3f}, {b[1]:.3f}), "
            f"table at {table_z:.3f} m, image in {DEBUG_IMAGE_TOPIC}"
        )
        self._node.get_logger().info(response.message)
        return response

    def _shirt_outline(self, image: Image, depth, matrix) -> np.ndarray:
        """Border pixels of the most certain object with the size of a shirt."""
        if not self._segment_client.wait_for_service(timeout_sec=FRESH_FRAME_TIMEOUT):
            raise FoldNotFound(f"{SEGMENT_OBJECTS_SERVICE} is not running")
        future = self._segment_client.call_async(SegmentObjects.Request(image=image))
        if not _wait(future.done, SEGMENT_TIMEOUT) or not future.result().success:
            raise FoldNotFound("vision did not segment the image")
        for found in sorted(future.result().objects, key=lambda o: -o.score):
            pixels = _clean(found.outline, depth.shape)
            if pixels is not None:
                area = _area(pixels, depth, matrix)
                self._node.get_logger().debug(f"{found.label}: {area:.3f} m2")
                if MIN_AREA < area < MAX_AREA:
                    return pixels
        raise FoldNotFound("no shirt in the camera image")

    def _fresh_image(self):
        """A camera image received after this call, or None."""
        received = []
        # Only while looking: a permanent subscription would cost CPU all the time
        subscription = self._node.create_subscription(
            Image,
            CAMERA_TOPIC,
            received.append,
            qos_profile_sensor_data,
            callback_group=self._group,
        )
        _wait(lambda: received, FRESH_FRAME_TIMEOUT)
        self._node.destroy_subscription(subscription)
        return received[0] if received else None

    def _camera_pose(self, frame_id: str):
        """Rotation matrix and position of the camera in base_link."""
        transform = self._tf_buffer.lookup_transform(
            BASE_FRAME, frame_id, rclpy.time.Time(), timeout=Duration(seconds=1.0)
        ).transform
        r, t = transform.rotation, transform.translation
        rotation = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
        return rotation, np.array([t.x, t.y, t.z])

    def _fail(self, response, message: str):
        self._node.get_logger().warning(message)
        response.success = False
        response.message = message
        return response


def _wait(condition, timeout: float) -> bool:
    deadline = time.time() + timeout
    while not condition() and time.time() < deadline:
        time.sleep(0.01)
    return bool(condition())


def _clean(outline, shape):
    """Outline (px) of the largest piece of a mask, or None when nothing is left."""
    if len(outline) < 3:
        return None
    mask = np.zeros(shape, np.uint8)
    cv2.fillPoly(mask, [np.int32([(p.x, p.y) for p in outline])], 1)
    # YOLOE joins separate pieces of a mask with thin lines; the opening cuts them
    thin = np.ones((shape[1] // 200 | 1,) * 2, np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, thin)
    pieces, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not pieces:
        return None
    return max(pieces, key=cv2.contourArea)[:, 0].astype(float)


def _rays(pixels, matrix) -> np.ndarray:
    return np.column_stack([pixels, np.ones(len(pixels))]) @ np.linalg.inv(matrix).T


def _deproject(pixels, depth, matrix) -> np.ndarray:
    """Camera-frame points (m) under the pixels; NaN where there is no depth."""
    u, v = pixels.astype(int).T
    z = depth[v, u].astype(float) * ZED_DEPTH_SCALE
    z[~np.isfinite(z) | (z <= 0.0)] = np.nan
    return _rays(pixels, matrix) * z[:, None]


def _area(pixels, depth, matrix) -> float:
    """Real area (m2) inside the outline, from the depth along its border."""
    points = _deproject(pixels, depth, matrix)
    points = points[np.isfinite(points[:, 2])]
    if len(points) < 0.5 * len(pixels):
        return 0.0
    return 0.5 * float(np.linalg.norm(np.cross(points, np.roll(points, -1, 0)).sum(0)))


def _draw(frame, grasp, release) -> None:
    """The fold on the image: green grasp, red release."""
    cv2.arrowedLine(frame, grasp, release, (255, 80, 0), 3, cv2.LINE_AA)
    cv2.circle(frame, grasp, 7, (0, 200, 0), -1)
    cv2.circle(frame, release, 7, (0, 0, 230), -1)
