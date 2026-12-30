#!/usr/bin/env python3
"""Browser panel for demo_recorder: live ZED, arm state, recording and replay.

Listens on 127.0.0.1 only, since it moves the arm and has no login; from another computer:
ssh -L 8091:localhost:8090 orin@<robot>, then open http://localhost:8091
"""

import functools
import json
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from frida_constants.vision_constants import CAMERA_TOPIC, REALSENSE_CAMERA_TOPIC
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from xarm_msgs.srv import SetInt16

from frida_il import episode_io

LIVE_WIDTH = 480  # small: video and commands share one SSH tunnel over Wi-Fi


class Panel(Node):
    def __init__(self):
        super().__init__("il_ui")
        self.root = self.declare_parameter("data_dir", "/workspace/src/il_data").value
        self.port = self.declare_parameter("port", 8090).value
        self.bridge = CvBridge()
        self.images = {}  # camera -> (latest image, when it came)
        self.status, self.status_at = {}, 0.0
        cameras = {"live": CAMERA_TOPIC}
        if self.declare_parameter("realsense", False).value:
            cameras["fixed"] = REALSENSE_CAMERA_TOPIC
        for name, topic in cameras.items():
            self.create_subscription(
                Image, topic, functools.partial(self._on_image, name), 1
            )
        self.create_subscription(String, "/il/status", self._on_status, 1)
        self.triggers = {
            name: self.create_client(Trigger, f"/il/{name}")
            for name in ("start", "stop", "discard", "cancel")
        }
        self.manual = self.create_client(SetBool, "/il/manual")
        self.gripper = self.create_client(SetBool, "/il/gripper")
        self.replay = self.create_client(SetInt16, "/il/replay")
        self.params = self.create_client(SetParameters, "/demo_recorder/set_parameters")

    def _on_image(self, camera: str, msg: Image):
        self.images[camera] = msg, time.monotonic()

    def _on_status(self, msg: String):
        self.status, self.status_at = json.loads(msg.data), time.monotonic()

    def snapshot(self) -> dict:
        now = time.monotonic()
        return {
            **self.status,
            "online": now - self.status_at < 2.0,
            "camera": now - self.images.get("live", (None, 0.0))[1] < 2.0,
        }

    def jpeg(self, camera: str) -> bytes | None:
        image, at = self.images.get(camera, (None, 0.0))
        if image is None or time.monotonic() - at > 2.0:
            return None
        frame = self.bridge.imgmsg_to_cv2(image, desired_encoding="bgr8")
        if frame.shape[1] > LIVE_WIDTH:
            height = round(frame.shape[0] * LIVE_WIDTH / frame.shape[1])
            frame = cv2.resize(
                frame, (LIVE_WIDTH, height), interpolation=cv2.INTER_AREA
            )
        return cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 60])[1].tobytes()

    def call(self, client, request, timeout: float = 60.0) -> dict:
        """Blocks an HTTP thread until the service answers; the node spins on another thread."""
        if not client.wait_for_service(timeout_sec=2.0):
            return {"ok": False, "message": "demo_recorder is not running"}
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            return {"ok": False, "message": "no answer from demo_recorder"}
        reply = future.result()
        if hasattr(reply, "results"):
            return {"ok": all(r.successful for r in reply.results), "message": ""}
        ok = reply.success if hasattr(reply, "success") else reply.ret == 0
        return {"ok": ok, "message": reply.message}

    def set_param(self, name: str, value) -> dict:
        request = SetParameters.Request(
            parameters=[Parameter(name, value=value).to_parameter_msg()]
        )
        return self.call(self.params, request, 5.0)

    def command(self, name: str, body: dict) -> dict:
        if name in self.triggers:
            return self.call(self.triggers[name], Trigger.Request())
        if name == "manual":
            return self.call(self.manual, SetBool.Request(data=bool(body["free"])))
        if name == "gripper":
            return self.call(self.gripper, SetBool.Request(data=bool(body["close"])))
        if name == "instruction":
            return self.set_param("instruction", str(body["text"]).strip())
        if name == "replay":
            speed = self.set_param("replay_speed", float(body["speed"]))
            if not speed["ok"]:
                return speed
            request = SetInt16.Request(data=int(body["index"]))
            return self.call(self.replay, request, 1800.0)
        return {"ok": False, "message": f"unknown command {name}"}


def make_handler(panel: Panel, page: bytes):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, body: bytes, kind: str, code: int = 200):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, data, code: int = 200):
            self._send(json.dumps(data).encode(), "application/json", code)

        def _local(self) -> bool:
            """Refuses other host names, so a web page cannot reach the arm through DNS tricks."""
            host = self.headers.get("Host", "").rsplit(":", 1)[0]
            return host in ("localhost", "127.0.0.1")

        def do_GET(self):
            if not self._local():
                return self._json({"message": "open it as localhost"}, 403)
            frame = re.fullmatch(r"/(frames|fixed)/(\d+)/(\d+)\.jpg", self.path)
            if self.path == "/":
                self._send(page, "text/html; charset=utf-8")
            elif self.path == "/api/status":
                self._json(panel.snapshot())
            elif self.path == "/api/episodes":
                self._json(episode_io.list_episodes(panel.root))
            elif self.path in ("/live.jpg", "/fixed.jpg"):
                # One frame per request: the page asks again once it arrived, so video never queues up
                jpeg = panel.jpeg(self.path[1:-4])
                if jpeg is None:
                    return self._json({"message": "no camera image"}, 503)
                self._send(jpeg, "image/jpeg")
            elif frame:
                folder = episode_io.episode_dir(panel.root, int(frame[2]))
                path = os.path.join(folder, frame[1], f"{int(frame[3]):06d}.jpg")
                if not os.path.exists(path):
                    return self._json({"message": "no such frame"}, 404)
                with open(path, "rb") as f:
                    self._send(f.read(), "image/jpeg")
            else:
                self._json({"message": "not found"}, 404)

        def do_POST(self):
            # The custom header cannot be sent by another site without a CORS preflight
            if not self._local() or self.headers.get("X-Frida-IL") != "1":
                return self._json({"ok": False, "message": "refused"}, 403)
            try:
                size = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(size) or b"{}")
                result = panel.command(self.path.removeprefix("/api/"), body)
            except (KeyError, TypeError, ValueError) as error:
                return self._json(
                    {"ok": False, "message": f"bad request: {error}"}, 400
                )
            self._json(result)

    return Handler


def main(args=None):
    rclpy.init(args=args)
    panel = Panel()
    share = get_package_share_directory("frida_il")
    with open(os.path.join(share, "web", "index.html"), "rb") as f:
        page = f.read()
    server = ThreadingHTTPServer(("127.0.0.1", panel.port), make_handler(panel, page))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    panel.get_logger().info(f"Panel at http://localhost:{panel.port}")
    try:
        rclpy.spin(panel)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        panel.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
