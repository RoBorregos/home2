#!/usr/bin/env python3

"""
Time a fixed route and print the table for the PR (robot or simulation).

  ros2 run task_manager nav_timing_route.py --ros-args \
    -p route:="kitchen/counter:dock:5,living_room/sofa,kitchen/counter:dock:30" -p label:=before

Each stop is location/sublocation[:dock][:seconds to hold there]. In simulation
add use_sim_time:=true. With handover:=true the
dock starts on the way in (go_to_and_dock).
"""

import json
import time

import rclpy
from frida_constants.navigation_constants import PHASE_TIMES_TOPIC
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import String
from task_manager.subtask_managers.nav_tasks import NavigationTasks
from task_manager.utils.status import Status
from task_manager.utils.task import Task

PHASES = ["undock", "resume", "clear", "plan", "pause", "drive", "align", "dock"]
DEFAULT_ROUTE = "kitchen/dinner_table:dock:5,living_room/sofa,kitchen/dinner_table:dock:30,start_location/safe_place"


def parse_route(text):
    """[(location, sublocation, dock, hold)]"""
    stops = []
    for item in text.split(","):
        place, *options = item.strip().split(":")
        location, _, sublocation = place.partition("/")
        hold = sum(float(o) for o in options if o != "dock")
        stops.append((location, sublocation, "dock" in options, hold))
    return stops


class TimingRoute(Node):
    def __init__(self):
        super().__init__("nav_timing_route")
        self.route = parse_route(self.declare_parameter("route", DEFAULT_ROUTE).value)
        self.handover = self.declare_parameter("handover", False).value
        self.label = self.declare_parameter("label", "run").value
        self.output = self.declare_parameter("output", "").value
        self.reports = []
        self.create_subscription(String, PHASE_TIMES_TOPIC, self._report_cb, 10)
        self.nav = NavigationTasks(self, task=Task.DEBUG)

    def _report_cb(self, msg):
        self.reports.append(json.loads(msg.data))

    def spin_for(self, seconds):
        clock = self.get_clock()  # simulated seconds with use_sim_time
        end = clock.now() + Duration(seconds=seconds)
        while clock.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def timed(self, name, call):
        """Run one request and pair it with the report nav_central publishes for it."""
        self.reports.clear()
        start = time.time()
        status, error = call()
        wall = time.time() - start
        self.spin_for(0.3)
        report = self.reports[-1] if self.reports else {}
        if status != Status.EXECUTION_SUCCESS:
            self.get_logger().error(f"{name} failed: {error}")
        return {"name": name, "ok": status == Status.EXECUTION_SUCCESS, "wall": wall, **report}

    def run(self):
        rows = []
        for location, sublocation, dock, hold in self.route:
            name = f"{location}/{sublocation}"
            if dock and self.handover:
                call = lambda: self.nav.go_to_and_dock(location, sublocation)  # noqa: E731
                rows.append(self.timed(f"{name} (go and dock)", call))
                self.spin_for(hold)
                continue
            rows.append(self.timed(name, lambda: self.nav.move_to_location(location, sublocation)))
            if dock and rows[-1]["ok"]:
                rows.append(self.timed(f"{name} (dock)", self.nav.dock_table))
            self.spin_for(hold)
        print(self.table(rows), flush=True)
        if self.output:
            with open(self.output, "a") as f:
                f.write(json.dumps({"label": self.label, "rows": rows}) + "\n")

    def table(self, rows):
        head = ["stop", "ok", "total", "not driving", *PHASES, "stopped", "recoveries"]
        lines = [f"### {self.label}", "", "| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
        for r in rows:
            phases = r.get("phases", {})
            cells = [r["name"], "yes" if r["ok"] else "NO", f"{r.get('total', r['wall']):.1f}"]
            cells.append(f"{r['not_driving']:.2f}" if "not_driving" in r else "-")
            cells += [f"{phases[p]:.2f}" if p in phases else "-" for p in PHASES]
            cells += [str(r.get("stopped_in_drive", "-")), str(r.get("recoveries", "-"))]
            lines.append("| " + " | ".join(cells) + " |")
        return "\n".join(lines)


def main(args=None):
    rclpy.init(args=args)
    node = TimingRoute()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
