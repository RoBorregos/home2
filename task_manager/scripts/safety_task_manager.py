#!/usr/bin/env python3
import time
from enum import Enum

import rclpy
from rclpy.node import Node
from task_manager.utils.logger import Logger
from task_manager.utils.status import Status
from task_manager.utils.subtask_manager import SubtaskManager, Task


class ExecutionStates(Enum):
    START = 0
    WAIT_DOOR_OPEN = 5
    GO_TO_SAFE_PLACE = 10
    SAY_ARRIVED = 20
    GO_BACK = 30
    WAIT_FOR_BUTTON = 40


class Retries(Enum):
    # Each failed try already waited NAV_STALL_TIMEOUT without progress
    NAVIGATION = 2


for i in ExecutionStates:
    for j in ExecutionStates:
        if i.value == j.value and i.name != j.name:
            raise ValueError(f"Duplicate value found: {i.value} for {i.name} and {j.name}")


class SafetyTaskManager(Node):
    def __init__(self):
        super().__init__("safety_task_node")
        Logger.info(self, "Initiating safety task manager")
        self.subtask_manager = SubtaskManager(self, task=Task.STORING_GROCERIES, mock_areas=[])
        # Room this run starts in (e.g. "entrance"); "" = set the pose via nav_ui as before.
        self.start_pose = self.declare_parameter("start_pose", "").value
        self.state = ExecutionStates.START
        # return self

    def nav_to(self, location: str, sub_location: str = "", say: bool = True) -> Status:
        Logger.info(self, f"Navigating to {location} {sub_location}")
        try:
            self.subtask_manager.manipulation.follow_face(False)
            self.subtask_manager.manipulation.clear_collision_objects()
            self.subtask_manager.manipulation.move_to_position("nav_pose")
            if say:
                self.subtask_manager.hri.say(text=f"Going to {location} {sub_location}", wait=False)

            result = Status.EXECUTION_ERROR
            retry = 0
            while result != Status.EXECUTION_SUCCESS and retry < Retries.NAVIGATION.value:
                result, error = self.subtask_manager.nav.move_to_location(location, sub_location)
                if result != Status.EXECUTION_SUCCESS:
                    Logger.warn(
                        self,
                        f"Navigation to {location} failed ({error}). "
                        f"Retry {retry + 1}/{Retries.NAVIGATION.value}",
                    )
                retry += 1
            return result
        except Exception as e:
            Logger.error(self, f"Error navigating to {location}: {e}")
            return Status.EXECUTION_ERROR

    def run(self):
        Logger.info(self, "starting safety")
        if self.start_pose:
            Logger.info(self, f"Relocalizing at {self.start_pose} (start_pose param)")
            status, error = self.subtask_manager.nav.relocalize(self.start_pose)
            if status != Status.EXECUTION_SUCCESS:
                Logger.warn(self, f"Relocalize failed ({error}); continuing anyway")
        # Wait for the start button to be pressed
        self.state = ExecutionStates.WAIT_FOR_BUTTON
        self.subtask_manager.hri.reset_task_status()
        while not self.subtask_manager.hri.start_button_clicked:
            rclpy.spin_once(self, timeout_sec=0.1)
        Logger.success(self, "Start button pressed, safety task will begin now")

        Logger.info(self, "Ready for open_door")
        self.state = ExecutionStates.WAIT_DOOR_OPEN
        while True:
            status, _ = self.subtask_manager.nav.check_door()
            if status == Status.EXECUTION_SUCCESS:
                Logger.success(self, "Door open")
                break
            rclpy.spin_once(self, timeout_sec=0.1)
            time.sleep(1)

        Logger.info(self, "Door OPENED GOING TO NEXT STAT")
        hres: Status = self.nav_to("inspection_point")

        Logger.info(self, f"hres: {hres}")

        self.state = ExecutionStates.SAY_ARRIVED

        Logger.info(self, "Saying")
        self.subtask_manager.hri.say(
            "Hello, My name is Frida, I'm a Friendly Robotic Interactive Domestic Asisstant. I'm here to help you!"
        )

        # self.subtask_manager.hri.send_display_answer("I couldn't understand you. Can you write your response here? (deus ex machina example)")

        self.subtask_manager.hri.reset_task_status()

        Logger.info(self, "Waiting for robot press")
        while not self.subtask_manager.hri.start_button_clicked:
            rclpy.spin_once(self, timeout_sec=0.1)
        Logger.success(self, "Start button pressed, safety task will begin now")
        self.subtask_manager.hri.reset_task_status()

        self.state = ExecutionStates.GO_TO_SAFE_PLACE

        Logger.info(self, "Going back")

        self.nav_to("exit")

        Logger.info(self, "Arrived")

        self.subtask_manager.hri.say("I've arrived.")
        self.subtask_manager.hri.reset_task_status()


def main(args=None):
    """Main function"""
    # print("Starting Storing Groceries Manager...")
    rclpy.init(args=args)
    node = SafetyTaskManager()

    try:
        node.run()
        # while rclpy.ok():
        #     rclpy.spin_once(node, timeout_sec=0.1)
        #     if node.run() == ExecutionStates.END:
        #         break
        node.subtask_manager.hri.say(text="Ending Safety Task...", wait=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
