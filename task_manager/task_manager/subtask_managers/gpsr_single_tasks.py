import time

from frida_constants.hri_constants import GPSR_COMMANDS
from frida_constants.vision_constants import (
    DETECTIONS_IMAGE_TOPIC,
    IMAGE_ORIENTED_TOPIC,
)
from task_manager.utils.baml_client.types import (
    AnswerQuestion,
    GetVisualInfo,
    GoTo,
    GrabChair,
    OperateDoor,
    OperateFurniture,
    PickFromFloor,
    PickObject,
    PlaceInTrash,
    PlaceObject,
    PourInto,
    ReleaseChair,
    SayWithContext,
)
from task_manager.utils.grasp_confirmation import count_by_class, picked_ok
from task_manager.utils.shelf_pick_logic import MIN_REACHABLE_SHELF_Z, levels_from_sorted_heights
from task_manager.utils.status import Status

from task_manager.subtask_managers.generic_tasks import GenericTask

RETRIES = 1
ASSIST_RETRIES = 2  # times to ask a person who is helping

# A pick/place location whose name contains one of these is treated as a shelf:
SHELF_FURNITURE_HINTS = ("shelf", "cabinet", "rack", "pantry", "bookcase")


def search_command(command, objects: list[object]):
    for object in objects:
        if hasattr(object, command):
            method = getattr(object, command)
            if callable(method):
                return method
    return None


class GPSRSingleTask(GenericTask):
    """Class to manage the GPSR task"""

    def __init__(self, subtask_manager):
        """Initialize the class"""
        super().__init__(subtask_manager)

        self.last_location = ""  # furniture the robot last navigated to
        self._shelf_objects: dict[int, list[str]] = {}  # the scan's labels per level
        self.shelf_level_heights: dict[int, float] = {}  # measured, 1 = lowest
        self._shelf_measured = False  # the scan boxes are only valid until the base moves
        self._moving_chair = False  # a person is carrying a chair behind the robot

    ## Nav
    def go_to(self, command: GoTo):
        """
        Navigate to a given location.

        Args:
            complement (str): The location to go to.
            characteristic (str, optional): Always empty.

        Purpose:
            - Go to a location.

        Preconditions:
            - The robot knows the location

        Behavior:
            - Move towards the specified location, while avoiding obstacles.

        Postconditions:
            - The robot is in the specified location
        """

        if isinstance(command, dict):
            command = GoTo(**command)

        self.subtask_manager.manipulation.move_to_position("nav_pose")
        location = self.subtask_manager.hri.query_location(command.location_to_go)[0]

        target = location.subarea if location.subarea else location.area
        pretty_target = target.replace("_", " ")
        self.subtask_manager.hri.say(f"Now I will go to the {pretty_target}.", wait=False)

        result, error = self.subtask_manager.nav.move_to_location(location.area, location.subarea)
        self.last_location = target
        self._shelf_measured = False
        return result, "arrived to:" + command.location_to_go

    def navigate_to(self, location: str, sublocation: str = "", say: bool = True):
        """Navigate to the location"""
        self.subtask_manager.manipulation.move_to_position("nav_pose")

        if say:
            target = sublocation if sublocation else location
            pretty_target = target.replace("_", " ")
            self.subtask_manager.hri.say(f"Now I will go to the {pretty_target}.", wait=False)

        result, error = self.subtask_manager.nav.move_to_location(location, sublocation)
        self.last_location = sublocation if sublocation else location
        self._shelf_measured = False
        return result

    ## Manipulation
    def _table_counts(self) -> dict:
        """Detect at the current pose and count detections per class."""
        _, dets = self.subtask_manager.vision.detect_objects()
        return count_by_class([d.classname for d in (dets or [])])

    def _confirm_pick_by_vision(self, target_label: str, before_counts: dict):
        """Re-look at the table; fail only if the picked object is clearly still there.

        Same feedback as the PPC task manager: the pick motion can report success
        while holding air, so only trust it if the target class count dropped.
        Returns (ok, after_counts) so a retry can reuse the fresh counts.
        """
        target = (target_label or "").lower()
        if not before_counts or before_counts.get(target, 0) == 0:
            # Nothing to compare against: stay lenient, trust the motion result.
            return True, before_counts
        self.subtask_manager.manipulation.move_to_position("table_stare")
        after = self._table_counts()
        if picked_ok(before_counts, after, target):
            return True, after
        return False, after

    def _at_shelf_furniture(self) -> bool:
        """True when the last navigated furniture is shelf-like (levels, not a table)."""
        loc = (self.last_location or "").lower()
        return any(hint in loc for hint in SHELF_FURNITURE_HINTS)

    def _measure_shelf(self) -> None:
        """Scan the shelf in front of the robot, once per stop."""
        if self._shelf_measured:
            return
        status, levels = self.subtask_manager.manipulation.scan_shelf()
        if status != Status.EXECUTION_SUCCESS or not levels:
            return
        # Manipulation numbers the levels lowest first, as levels_from_sorted_heights.
        self.shelf_level_heights = levels_from_sorted_heights([h for h, _ in levels])
        self._shelf_objects = {i + 1: objects for i, (_, objects) in enumerate(levels)}
        self._shelf_measured = True

    def _pick_from_shelf(self, object_name: str):
        """Pick from the scanned shelf: manipulation finds the object's level (where the
        scan saw it first), faces it, grasps and backs out."""
        self._measure_shelf()
        if not self._shelf_measured:
            return Status.TARGET_NOT_FOUND
        target = object_name.lower()
        hint = next(
            (
                level
                for level, objects in sorted(self._shelf_objects.items())
                if target in (o.lower() for o in objects)
            ),
            0,
        )
        s = self.subtask_manager.manipulation.pick_object(
            object_name, from_shelf=True, shelf_level=hint
        )
        level = self.subtask_manager.manipulation.last_shelf_level
        if s == Status.EXECUTION_SUCCESS and not self._confirm_pick_shelf(target, level):
            return Status.EXECUTION_ERROR
        return s

    def _confirm_pick_shelf(self, target: str, level: int) -> bool:
        """Rescan; fail only if ``target`` is still on the level it was picked from.

        The pick can report success while holding air. The held object is closer to the
        camera than the ZED's minimum depth, so the scan does not file it on a level.
        Two of the same object on one level read as a miss.
        """
        self._shelf_measured = False
        self._measure_shelf()
        if not self._shelf_measured or not level:
            return True  # nothing to compare against: trust the pick
        return target not in (o.lower() for o in self._shelf_objects.get(level, []))

    def pick_object(self, command: PickObject):
        """
        Picks an object from a designated picking spot.

        Args:
            object_to_pick (str): Description of the object to pick.

        Purpose:
            To enable the robot to pick up an object.

        Preconditions:
            - The robot must be at the picking spot.
            - The object must be present on the picking spot.

        Behavior:
            - Executes the necessary manipulation to pick the object from the picking spot.

        Postconditions:
            - The robot holds the object.

        Pseudocode:
            - pick_object(complement)
        """
        if isinstance(command, dict):
            command = PickObject(**command)
        self._moving_chair = False
        self.subtask_manager.nav.dock_table()
        self.subtask_manager.hri.publish_display_topic(DETECTIONS_IMAGE_TOPIC)

        if self._at_shelf_furniture():
            self.subtask_manager.hri.say(f"I will pick the {command.object_to_pick}.", wait=False)
            current_try = 0
            while current_try < RETRIES:
                s = self._pick_from_shelf(command.object_to_pick)
                if s == Status.EXECUTION_SUCCESS:
                    self.subtask_manager.hri.say(
                        f"I have picked the {command.object_to_pick}.", wait=True
                    )
                    return s, f"picked {command.object_to_pick}"
                self._shelf_measured = False  # rescan: the base may have moved (docking)
                self.subtask_manager.hri.say("My picking plan failed. I will try again", wait=True)
                current_try += 1
            return self.deus_pick(command)

        self.subtask_manager.manipulation.move_to_position("table_stare")
        self.subtask_manager.hri.say(f"I will pick the {command.object_to_pick}.", wait=False)

        current_try = 0

        while True:
            s, detections = self.subtask_manager.vision.detect_objects()
            current_try += 1

            if current_try >= RETRIES:
                self.subtask_manager.hri.say(
                    f"I could not see the object. Please hand me the {command.object_to_pick}."
                )
                return self.deus_pick(command)

            if len(detections) == 0:
                self.subtask_manager.hri.say("I didn't find any object. I will try again.")
                continue
            if s == Status.EXECUTION_SUCCESS:
                break

        labels = self.subtask_manager.vision.get_labels(detections)
        s, closest = self.subtask_manager.hri.find_closest(labels, command.object_to_pick)
        object_to_pick = closest.results[0]
        before_counts = count_by_class(labels)
        current_try = 0
        while True:
            if current_try >= RETRIES:
                return self.deus_pick(command)
            s = self.subtask_manager.manipulation.pick_object(object_to_pick)
            if s == Status.EXECUTION_SUCCESS:
                # PPC-style feedback: verify with vision that the object actually
                # left the table before claiming (and delivering) the pick.
                confirmed, after_counts = self._confirm_pick_by_vision(
                    object_to_pick, before_counts
                )
                if confirmed:
                    self.subtask_manager.hri.say(
                        f"I have picked the {command.object_to_pick}.", wait=True
                    )
                    return s, f"picked {command.object_to_pick}"
                self.subtask_manager.hri.say(
                    f"The {command.object_to_pick} is still there. I will try again.",
                    wait=True,
                )
                before_counts = after_counts  # fresh scene is the new baseline
            else:
                self.subtask_manager.hri.say("My picking plan failed. I will try again", wait=True)
            current_try += 1

    def timeout(self, timeout: int = 2):
        start_time = time.time()
        while (time.time() - start_time) < timeout:
            pass

    def deus_pick(self, command: PickObject):
        deus_machina_retries = 0
        self.subtask_manager.hri.say(
            f"I couldn't make a pick on my own. I will require some help picking the {command.object_to_pick}!"
        )
        while True:
            if deus_machina_retries >= RETRIES:
                self.subtask_manager.hri.say(
                    "I couldn't hear your confirmation, I will abort picking the object."
                )
                return Status.TARGET_NOT_FOUND, ""
            s, res = self.subtask_manager.hri.confirm(
                f"Have you placed the {command.object_to_pick} on my gripper?"
            )
            if res == "yes":
                self.subtask_manager.hri.say("Thank you. I will close my gripper")
                return self.subtask_manager.manipulation.close_gripper(), ""
            elif res == "no":
                return Status.TARGET_NOT_FOUND, ""

            else:
                deus_machina_retries += 1

    ## Manipulation
    def place_object(self, command: PlaceObject):
        """
        Places an object in the available location.

        Args:
            None

        Purpose:
            - To place an object

        Preconditions:
            - The robot must have an object.
            - The robot must be in front of the placing location.

        Behaviour:
            - Attempts to place the object in the specified location if possible.

        Postconditions:
            - The robot is in front of the placing location without the object.

        Pseudocode:
            place()
        """

        if self._moving_chair:  # a changed command returns the chair as any held object
            return self.release_chair()

        place_retries = 0
        self.subtask_manager.hri.say("I will place the object.", wait=False)

        if self._at_shelf_furniture():
            self._measure_shelf()
            reachable = sorted(
                h for h in self.shelf_level_heights.values() if h >= MIN_REACHABLE_SHELF_Z
            )
            levels = {h: lvl for lvl, h in self.shelf_level_heights.items()}
            for height in reachable[:RETRIES]:
                self._measure_shelf()  # again after a failure: the base may have moved
                # Manipulation faces the level and places within the scanned board.
                s = self.subtask_manager.manipulation.place_on_shelf(level=levels[height])
                if s == Status.EXECUTION_SUCCESS:
                    self.subtask_manager.hri.say("I have placed the object.")
                    return Status.EXECUTION_SUCCESS, "placed"
                self._shelf_measured = False
            # All levels failed: fall through to the human-help fallback below.
        else:
            while place_retries < RETRIES:
                s = self.subtask_manager.manipulation.place()
                if s == Status.EXECUTION_SUCCESS:
                    self.subtask_manager.hri.say("I have placed the object.")
                    return Status.EXECUTION_SUCCESS, "placed"
                place_retries += 1

        return self.deus_place()

    def deus_place(self):
        self.subtask_manager.hri.say(
            "I couldn't place the object. Please help me place the object. When you confirm you have grabbed the object, I will open my gripper, so that you can place it."
        )

        deus_place_retries = 0
        while True:
            if deus_place_retries >= RETRIES:
                self.subtask_manager.hri.say(
                    "I couldn't hear your confirmation, I will abort placing the object."
                )
                return Status.EXECUTION_ERROR, ""
            s, res = self.subtask_manager.hri.confirm("Have you picked the object in my gripper?")
            if res == "yes":
                self.subtask_manager.hri.say("Thank you. I will open my gripper")
                return (
                    self.subtask_manager.manipulation.open_gripper(),
                    "placed with deus ex machina",
                )
            else:
                deus_place_retries += 1

    def _visible_label(self, name: str) -> str:
        """Label of the detection closest to ``name`` in the current view, or ""."""
        status, detections = self.subtask_manager.vision.detect_objects()
        if status != Status.EXECUTION_SUCCESS or not detections:
            return ""
        labels = self.subtask_manager.vision.get_labels(detections)
        _, closest = self.subtask_manager.hri.find_closest(labels, name)
        return closest.results[0] if closest.results else ""

    ## HRI, Manipulation
    def pick_from_floor(self, command: PickFromFloor):
        """Ask a person to hand over an object from the floor: the arm cannot reach there yet."""
        self._moving_chair = False
        self.subtask_manager.manipulation.move_to_position("receive_object")
        self.subtask_manager.manipulation.open_gripper()
        self.subtask_manager.hri.say(f"The {command.object_to_pick} is on the floor.")
        return self.deus_pick(command)

    ## Manipulation
    def place_in_trash(self, command: PlaceInTrash):
        """Drop the held object in the trash bin in front of the robot, as in Pick and Place."""
        self.subtask_manager.hri.say("I will put the object in the trash bin.", wait=False)
        status = self.subtask_manager.manipulation.place(is_trash=True)
        if status == Status.EXECUTION_SUCCESS:
            return status, "placed in the trash bin"
        return self.deus_place()

    ## Manipulation, Nav, Vision
    def pour_into(self, command: PourInto):
        """Pour the held object into a container of the table in front of the robot."""
        name, container = command.object_to_pour, command.container
        self.subtask_manager.hri.publish_display_topic(DETECTIONS_IMAGE_TOPIC)
        self.subtask_manager.hri.say(f"I will pour the {name} into the {container}.", wait=False)
        self.subtask_manager.nav.dock_table()
        self.subtask_manager.manipulation.move_to_position("table_stare")
        label = self._visible_label(container)
        if not label:
            self.subtask_manager.hri.say(f"I cannot see the {container}.")
            return Status.TARGET_NOT_FOUND, f"{container} not found"
        status = self.subtask_manager.manipulation.pour(name, label, object_already_grasped=True)
        if status != Status.EXECUTION_SUCCESS:
            self.subtask_manager.hri.say(f"I could not pour the {name}.")
            return status, f"could not pour the {name}"
        return status, f"poured the {name} into the {container}"

    ## HRI, Vision
    def _operate_with_help(self, target: str, operation: str):
        """Ask a person to open or close ``target`` and check the result.

        The arm has no skill for it yet. The rulebook accepts help if the robot says what it
        needs, supervises it and verifies the outcome.
        """
        state, opposite = ("open", "closed") if operation == "open" else ("closed", "open")
        hri = self.subtask_manager.hri
        hri.publish_display_topic(IMAGE_ORIENTED_TOPIC)
        self.subtask_manager.manipulation.move_to_position("front_stare")
        hri.say(f"I cannot {operation} the {target} on my own, so I need your help.")
        _, answer = hri.confirm(
            f"Please {operation} the {target}. Is it {state} now?", retries=ASSIST_RETRIES
        )
        if answer == "yes" and self._looks(target, opposite, state):
            _, answer = hri.confirm(
                f"The {target} still looks {opposite} to me. Is it {state}?",
                retries=ASSIST_RETRIES,
            )
        if answer != "yes":
            hri.say(f"The {target} is not {state}. I will go on.", wait=False)
            return Status.EXECUTION_ERROR, f"{target} not {state}"
        hri.say(f"Thank you. The {target} is {state}.")
        return Status.EXECUTION_SUCCESS, f"{target} {state} with the help of a person"

    def _looks(self, target: str, state: str, other: str) -> bool:
        """Whether the camera clearly shows ``target`` in ``state`` and not in ``other``."""
        outcome = self.subtask_manager.vision.moondream_query(
            f"Is the {target} open or closed? Answer with one word."
        )
        # A bare status when the service is down
        answer = outcome[1].lower() if isinstance(outcome, tuple) else ""
        return state in answer and other not in answer

    def operate_door(self, command: OperateDoor):
        """Open or close an entrance, exit or interior door, with help."""
        return self._operate_with_help(command.door, command.operation)

    def operate_furniture(self, command: OperateFurniture):
        """Open or close a movable part of a furniture or appliance, with help."""
        return self._operate_with_help(command.furniture, command.operation)

    ## HRI
    def grab_chair(self, command: GrabChair):
        """Ask a person to take the chair and follow the robot to its destination."""
        hri = self.subtask_manager.hri
        hri.say(f"I cannot move the {command.chair} on my own, so I need your help.")
        _, answer = hri.confirm(
            f"Please take the {command.chair} and follow me. Do you have it?",
            retries=ASSIST_RETRIES,
        )
        if answer != "yes":
            return Status.EXECUTION_ERROR, f"nobody took the {command.chair}"
        self._moving_chair = True
        return Status.EXECUTION_SUCCESS, f"a person is carrying the {command.chair}"

    def release_chair(self, command: ReleaseChair | None = None):
        """Ask the person who carries the chair to leave it here, and check that it is done."""
        hri = self.subtask_manager.hri
        _, answer = hri.confirm(
            "Please leave the chair here. Is it in its place?", retries=ASSIST_RETRIES
        )
        if answer != "yes":
            return Status.EXECUTION_ERROR, "the chair was not left in its place"
        self._moving_chair = False
        hri.say("Thank you for your help.", wait=False)
        return Status.EXECUTION_SUCCESS, "chair moved with the help of a person"

    ## HRI
    def say_with_context(self, command: SayWithContext):
        """
        Say something grounded on the information known to the robot, which can include the results of
        previous executions, robot information, and general knowledge information.

        Args:
            complement (str): The original command.
            characteristic (str): the information to fetch, which can be a previous command or information to answer.

        Purpose:
            - To generate and vocalize a response based on the robot's available information, which may
            include execution results, robot-specific data, or general knowledge.

        Preconditions:
            - The necessary information must be available in the robot's database.

        Behavior:
            - If a command name is specified, fetch the execution results of the last command.
            - Use the provided complement to elaborate a response.
            - Generate the response using a language model and the fetched information.
            - Say the generated response.

        Postconditions:
            None.

        Pseudocode:
            say(llm_response(complement, fetch_info(characteristic)))
        """

        if isinstance(command, dict):
            command = SayWithContext(**command)

        context = command.previous_command_info[0]

        if context == "introduction":
            self.subtask_manager.hri.say("Hello, I am Frida. Nice to meet you.")
            return Status.EXECUTION_SUCCESS, "success"

        if context in GPSR_COMMANDS:
            s, history = self.subtask_manager.hri.query_command_history(
                query=command.user_instruction,
                action=command.previous_command_info[0],
            )
            last_command = history[0]
            s, answer = self.subtask_manager.hri.answer_with_context(
                command.user_instruction,
                f"Result of executing {context} function on the context provided: {last_command.result}.",
            )
            self.subtask_manager.hri.say(answer, wait=True)
            return Status.EXECUTION_SUCCESS, "success"
        else:
            s, response, score = self.subtask_manager.hri.answer_question(
                command.previous_command_info[0]
            )

            self.subtask_manager.hri.say(response, wait=True)
            return Status.EXECUTION_SUCCESS, "success"

    ## HRI
    def answer_question(self, command: AnswerQuestion):
        """
        Answers a user's question by asking, confirming, and responding.

        Args:
            complement (str, optional): Always empty.
            characteristic (str, optional): Always empty.

        Purpose:
            To answer the user's question by following a structured process.

        Preconditions:
            The robot must be in front of the user.

        Behavior:
            - Ask a question.
            - Confirm the question.
            - Provide an answer to the question.

        Postconditions:
            None.

        Pseudocode:
            while get_question():
                if confirm_question():
                    contextual_say('Please answer my question', question)
        """

        def confirm_question(interpreted_text, target_info):
            return f"Is your question: {target_info}?"

        status, question = self.subtask_manager.hri.ask_and_confirm(
            "Please ask your question",
            "LLM_question",
            context="The user was asked to say a question. We want to infer his question from the response",
            confirm_question=confirm_question,
            retries=3,
            min_wait_between_retries=5.0,
            skip_extract_data=True,
            always_confirm=True,
        )

        if status != Status.EXECUTION_SUCCESS:
            self.subtask_manager.hri.say("I am sorry, I could not understand your question.")
            return Status.TARGET_NOT_FOUND, ""

        question = SayWithContext(
            action="say_with_context",
            user_instruction=f"Please answer my question: {question}",
            previous_command_info=[question],
        )
        return self.say_with_context(question)

    ## Vision
    def get_visual_info(self, command: GetVisualInfo):
        """
        Retrieves visual information about an object based on the specified complement
        and optional characteristic.

        Args:
            complement (str): A descriptor indicating the type of object to analyze.
                Expected values include "biggest object", "largest object",
                "smallest object", "heaviest object", "lightest object",
                or "thinnest object".
            characteristic (str, optional): A filter specifying the object category
                to consider (e.g., "object category"). If empty, there is no filter.

        Purpose:
            To obtain specific data about an object in an image.

        Preconditions:
            The camera must be positioned appropriately to capture the required frame.

        Behavior:
            Analyzes the image to extract the requested data, applying the
            characteristic filter if provided.

        Postconditions:
            The robot saves the specified information for further use.
        """
        if isinstance(command, dict):
            command = GetVisualInfo(**command)

        # Moondream answers about the live image — show the camera feed
        self.subtask_manager.hri.publish_display_topic(IMAGE_ORIENTED_TOPIC)

        status, result = self.subtask_manager.vision.visual_info(
            command.measure, command.object_category
        )

        self.subtask_manager.hri.say(f"{result}", wait=False)

        return status, result
