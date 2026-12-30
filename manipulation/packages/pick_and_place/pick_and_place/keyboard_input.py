#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from frida_interfaces.action import ManipulationAction
from frida_interfaces.msg import FoldParams, ManipulationTask
import time
from geometry_msgs.msg import PointStamped, PoseStamped
from frida_interfaces.msg import ObjectDetectionArray
from pick_and_place.utils.perception_utils import point_in_range
from frida_constants.vision_constants import (
    DETECTIONS_TOPIC,
    ZERO_SHOT_DETECTIONS_TOPIC,
)
from frida_constants.manipulation_constants import (
    GENERATE_GRASPS_SERVICE,
    GRASP_CLASS_BOX,
    GRASP_CLASS_CYLINDRICAL,
    GRASP_CLASS_RIM,
    GRASP_CLASS_ROUND,
    MANIPULATION_ACTION_SERVER,
)
from pick_and_place.pipelines.classification import (
    PICK_STRATEGY_BOWL,
    PICK_STRATEGY_GEOMETRIC,
    PICK_STRATEGY_GPD,
    resolve_pick_strategy,
)
from frida_interfaces.srv import GenerateGrasps
import json


class KeyboardInput(Node):
    def __init__(self):
        super().__init__("keyboard_input")

        self.declare_parameter("min_distance", 0.0)
        self.declare_parameter("max_distance", float("inf"))

        self.min_distance = self.get_parameter("min_distance").value
        self.max_distance = self.get_parameter("max_distance").value

        callback_group = rclpy.callback_groups.ReentrantCallbackGroup()

        self._action_client = ActionClient(
            self,
            ManipulationAction,
            MANIPULATION_ACTION_SERVER,
            callback_group=callback_group,
        )
        self._generate_grasps_client = self.create_client(
            GenerateGrasps, GENERATE_GRASPS_SERVICE, callback_group=callback_group
        )
        self.objects = []  # Example list of objects

        qos = rclpy.qos.QoSProfile(
            depth=10, reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT
        )

        # Add subscriber for objects
        self.objects_subscription = self.create_subscription(
            ObjectDetectionArray,
            DETECTIONS_TOPIC,
            self.objects_callback,
            qos,
            callback_group=callback_group,
        )

        self.zero_shot_subscription = self.create_subscription(
            ObjectDetectionArray,
            ZERO_SHOT_DETECTIONS_TOPIC,
            self.objects_callback,
            qos,
            callback_group=callback_group,
        )

        self.clicked_point = None
        self.clicked_point_subscription = self.create_subscription(
            PointStamped,
            "/clicked_point",
            self.clicked_point_callback,
            qos,
            callback_group=callback_group,
        )

    def clicked_point_callback(self, msg):
        self.clicked_point = msg
        self.get_logger().info(
            f"Clicked point received: x={msg.point.x}, y={msg.point.y}, z={msg.point.z}"
        )

    def objects_callback(self, msg):
        # Assuming msg contains a list of object names
        for detection in msg.detections:
            if detection.label_text not in self.objects and point_in_range(
                detection.point3d, self.min_distance, self.max_distance
            ):
                self.objects.append(detection.label_text)

    def send_pick_request(
        self,
        object_name,
        scan_environment=False,
        in_configuration=False,
        from_shelf=False,
        shelf_level=0,
    ):
        self.get_logger().warning(f"Sending pick request for: {object_name}")

        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Action server in pick not available!")
            return

        goal_msg = ManipulationAction.Goal()
        goal_msg.task_type = ManipulationTask.PICK
        goal_msg.pick_params.object_name = object_name
        goal_msg.pick_params.min_distance = self.min_distance
        goal_msg.pick_params.max_distance = self.max_distance
        goal_msg.scan_environment = scan_environment
        goal_msg.pick_params.in_configuration = in_configuration
        goal_msg.pick_params.from_shelf = from_shelf
        goal_msg.pick_params.shelf_level = shelf_level
        self.get_logger().info(f"Sending pick request for: {object_name}")
        future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback
        )
        future.add_done_callback(lambda f: self.goal_response_callback(f, object_name))
        self.get_logger().info(f"Pick request for {object_name} sent")

    def scan_shelf(self):
        """SCAN_SHELF: the core surveys the shelf; prints each level and what is on it."""
        result = self._run_task(ManipulationTask.SCAN_SHELF)
        if result is None or not result.success:
            print("Shelf scan failed")
            return
        for i, level in enumerate(result.shelf_levels, start=1):
            print(
                f"  L{i}: z={level.height:.3f} clear={level.clearance:.2f} "
                f"x[{level.front_x:.2f},{level.back_x:.2f}] objects={list(level.objects)}"
            )

    def fold_shirt(self, step, look_only):
        """FOLD: one of the four folds, or only its points."""
        params = FoldParams(step=step, look_only=look_only)
        result = self._run_task(ManipulationTask.FOLD, fold_params=params)
        print(f"Fold {step}: {'done' if result and result.success else 'FAILED'}")

    def _run_task(self, task_type, timeout=120.0, **params):
        """Send a ManipulationAction goal and wait for its result; None on failure."""
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Manipulation action server not available!")
            return None
        goal = ManipulationAction.Goal(task_type=task_type, **params)
        future = self._action_client.send_goal_async(
            goal, feedback_callback=self.feedback_callback
        )
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("Goal rejected")
            return None
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=timeout)
        return result.result().result if result.done() else None

    def preview_grasps(self, object_name):
        if not self._generate_grasps_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error("generate_grasps service unavailable")
            return
        request = GenerateGrasps.Request()
        request.object_name = object_name
        request.num_samples = 0
        future = self._generate_grasps_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        response = future.result()
        if response is None:
            self.get_logger().error("generate_grasps timed out")
            return
        print(response.message)
        strategy = resolve_pick_strategy(object_name)
        if not response.success:
            print(f"pick strategy: {strategy} (the generator found no grasp)")
            return
        for i, (pose, score, approach) in enumerate(
            zip(response.grasps, response.scores, response.approaches)
        ):
            p = pose.pose.position
            print(
                f"{i} {approach} score={score:.2f} tip=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})"
            )
        obj, d = response.object, response.object.dimensions
        print(
            f"fitted {obj.type} {d.x:.3f} x {d.y:.3f} x {d.z:.3f}, "
            f"class={response.grasp_class}, deformable={response.deformable}"
        )

        # Strategy keys match the generator's class
        expected = {
            PICK_STRATEGY_BOWL: {GRASP_CLASS_RIM},
            PICK_STRATEGY_GEOMETRIC: {
                GRASP_CLASS_BOX,
                GRASP_CLASS_CYLINDRICAL,
                GRASP_CLASS_ROUND,
            },
        }.get(strategy, {strategy})
        if strategy == PICK_STRATEGY_GPD:
            verdict = "these candidates are not used"
        elif response.grasp_class in expected:
            verdict = "OK, same class as the generator"
        else:
            verdict = f"MISMATCH, the generator measured '{response.grasp_class}'"
        print(f"pick strategy: {strategy} ({verdict}; shelf or use_gpd force gpd)")

    def send_place_request(
        self,
        is_shelf=False,
        shelf_level=0,
        table_height=None,
        table_height_tolerance=None,
        close_to="",
        special_request_position=None,
        special_request_object=None,
    ):
        self.get_logger().warning("Sending place request")

        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Action server in place not available!")
            return

        goal_msg = ManipulationAction.Goal()
        goal_msg.task_type = ManipulationTask.PLACE
        goal_msg.place_params.is_shelf = is_shelf
        goal_msg.place_params.shelf_level = shelf_level
        goal_msg.place_params.close_to = close_to
        goal_msg.scan_environment = is_shelf
        if table_height is not None and table_height_tolerance is not None:
            goal_msg.place_params.table_height = table_height
            goal_msg.place_params.table_height_tolerance = table_height_tolerance
        if special_request_position is not None and special_request_object is not None:
            special_request_msg = {
                "request": "close_by",
                "object": special_request_object,
                "position": special_request_position,
            }
            special_request_msg = json.dumps(special_request_msg)
            goal_msg.place_params.special_request = special_request_msg
        self.get_logger().info("Sending place request")
        self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback
        )
        self.get_logger().info("Place request sent")

    def send_pour_request(self, object_name, bowl_name, object_already_grasped=False):
        self.get_logger().warning(f"Sending pour request for: {object_name}")

        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Action server in pour request not available!")
            return

        goal_msg = ManipulationAction.Goal()
        goal_msg.task_type = ManipulationTask.POUR
        goal_msg.pour_params.object_name = object_name
        goal_msg.pour_params.bowl_name = bowl_name
        goal_msg.pour_params.object_already_grasped = object_already_grasped

        self.get_logger().info(f"Sending pour request for: {object_name}")
        self.get_logger().info(f"Pouring into: {bowl_name}")
        self.get_logger().info(f"Object already grasped: {object_already_grasped}")
        self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback
        )

        self.get_logger().info("Pour request sent")

    def send_place_on_clicked_point_request(self):
        self.get_logger().warning("Sending place on point request")

        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Action server in place not available!")
            return

        goal_msg = ManipulationAction.Goal()
        goal_msg.task_type = ManipulationTask.PLACE
        goal_msg.place_params.forced_pose = PoseStamped()

        goal_msg.place_params.forced_pose.header.frame_id = (
            self.clicked_point.header.frame_id
        )
        goal_msg.place_params.forced_pose.pose.position.x = self.clicked_point.point.x
        goal_msg.place_params.forced_pose.pose.position.y = self.clicked_point.point.y
        goal_msg.place_params.forced_pose.pose.position.z = self.clicked_point.point.z

        self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback
        )
        self.get_logger().info("Place request sent")

    def feedback_callback(self, feedback_msg):
        self.get_logger().info(f"Feedback received: {feedback_msg.feedback}")

    def refresh_objects(self):
        self.get_logger().info("Refreshing objects list...")
        self.objects = []
        # Spin for 1 second to receive messages
        start_time = time.time()
        while time.time() - start_time < 1.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info("Objects list refreshed.")

    def goal_response_callback(self, future, object_name):
        try:
            response = future.result()
            if response.accepted:
                self.get_logger().info(f"Goal accepted for {object_name}")
            else:
                self.get_logger().error(f"Goal rejected for {object_name}")
        except Exception as e:
            self.get_logger().error(f"Exception while sending goal: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardInput()

    try:
        while rclpy.ok():
            node.refresh_objects()
            print("\nAvailable objects:")
            for i, obj in enumerate(node.objects, start=1):
                print(f"{i}. {obj}")
            print("-2. Refresh objects list")
            print("-3. Place")
            print("-4. Place on shelf (level of the -12 scan)")
            print("-5. Place on shelf (with plane height)")
            print("-6. Pour")
            print("-7. Place on clicked point")
            print("-8. Place closeto")
            print("-9. Special Request Place")
            print("-10. Pour (object already grasped)")
            print("-11. Pick from shelf (after -12)")
            print("-12. Scan the shelf in front (MOVES THE ARM)")
            print("-13. Preview grasp candidates (no motion)")
            print("-14. Fold a T-shirt (MOVES THE ARM)")
            print("q. Quit")

            choice = input("\nEnter your choice: ")
            if choice.lower() == "q":
                break

            if choice.lower() == "q":
                break
            elif choice == "-2":
                node.refresh_objects()
            elif choice == "-3":
                node.send_place_request()
            elif choice == "-4":
                lvl = input("Shelf level (1 = lowest): ").strip()
                if lvl.isdigit() and int(lvl) > 0:
                    node.send_place_request(is_shelf=True, shelf_level=int(lvl))
                else:
                    print("Invalid level.")
            elif choice == "-5":
                # receive two floats, height and height tolerance
                height = input("Enter height (in m -> e.g. 0.3): ")
                height_tolerance = input("Enter height tolerance (in m): ")
                try:
                    height = float(height)
                    height_tolerance = float(height_tolerance)
                    node.get_logger().info(
                        f"Sending place request on shelf with height: {height} and tolerance: {height_tolerance}"
                    )
                    node.send_place_request(
                        is_shelf=True,
                        table_height=height,
                        table_height_tolerance=height_tolerance,
                    )
                except ValueError:
                    print(
                        "Invalid input. Please enter valid numbers for height and tolerance."
                    )
            elif choice == "-6":
                # receive object name
                object_name = input("Enter object name: ")
                bowl_name = input("Enter bowl name: ")
                node.send_pour_request(object_name, bowl_name)

            elif choice == "-7":
                print("Use rviz to click a point on the robot's base.")
                start_time = time.time()
                node.clicked_point = None
                while node.clicked_point is None and time.time() - start_time < 10:
                    rclpy.spin_once(node, timeout_sec=0.1)
                if node.clicked_point is not None:
                    node.send_place_on_clicked_point_request()
                else:
                    print("No point clicked within the time limit. Please try again.")

            elif choice == "-8":
                close_to = input("Close to object: ")
                try:
                    node.get_logger().info(f"Sending place request close to {close_to}")
                    node.send_place_request(
                        is_shelf=True,
                        table_height=0.8,
                        table_height_tolerance=0.2,
                        close_to=close_to,
                    )
                except ValueError:
                    print("Invalid input.")
            elif choice == "-9":
                print("Special Request Place")
                print("Options: close, front, back, left, right")
                special_request_position = (
                    input("Enter your special request: ").strip().lower()
                )
                if special_request_position not in [
                    "close",
                    "front",
                    "back",
                    "left",
                    "right",
                ]:
                    print("Invalid special request. Please try again.")
                    return

                special_request_object = (
                    input("Enter the object for the special request: ").strip().lower()
                )

                node.send_place_request(
                    special_request_position=special_request_position,
                    special_request_object=special_request_object,
                )

            elif choice == "-10":
                object_name = input("Enter object name (in gripper): ")
                bowl_name = input("Enter bowl name: ")
                node.send_pour_request(
                    object_name, bowl_name, object_already_grasped=True
                )

            elif choice == "-11":
                object_name = input("Enter object name on shelf: ")
                lvl = input("Shelf level (Enter = find it): ").strip()
                node.send_pick_request(
                    object_name,
                    from_shelf=True,
                    shelf_level=int(lvl) if lvl.isdigit() else 0,
                )

            elif choice == "-12":
                node.scan_shelf()

            elif choice == "-13":
                number = input("Object number: ")
                if number.isdigit() and 0 < int(number) <= len(node.objects):
                    node.preview_grasps(node.objects[int(number) - 1])
                else:
                    print("Invalid choice. Please try again.")

            elif choice == "-14":
                step = input("Fold 1-4, in order: ").strip()
                if step in ("1", "2", "3", "4"):
                    look = input("Only look for the points? [Y/n]: ").strip().lower()
                    node.fold_shirt(int(step), look != "n")
                else:
                    print("Invalid fold.")

            elif choice.isdigit():
                try:
                    choice_num = int(choice)
                    if 0 <= choice_num - 1 < len(node.objects):
                        node.send_pick_request(node.objects[choice_num - 1])
                    else:
                        print("Invalid choice. Please try again.")
                except ValueError:
                    print("Invalid input. Please enter a number.")
            else:
                node.send_pick_request(choice)

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
