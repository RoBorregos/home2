"""The picked item file: the core's last pick outcome as JSON, {} when it perceived nothing."""

import json
import os
from pathlib import Path
from typing import Optional

import numpy as np
from geometry_msgs.msg import PoseStamped
from perception_3d.geometric_grasps import fit_box
from scipy.spatial.transform import Rotation as R

from pick_and_place.pipelines.pick import (
    GraspSet,
    Perceived,
    _cloud_points,
    _fitted_height,
    _top_down_pick_height,
)
from pick_and_place.robot.geometry import offset_along_approach, set_quaternion

MISSING = -99999  # item file value for a missing number


def save(path: str, arm, outcome, log) -> None:
    """Replace the item file with the outcome's record; an empty path skips it."""
    if path:
        _write(path, record(arm, outcome, log), log)


def load(path: str) -> dict:
    """The item file's record; {} without a path, a file or a JSON object."""
    try:
        item = json.loads(Path(path).read_text()) if path else {}
    except (OSError, ValueError):
        return {}
    return item if isinstance(item, dict) else {}


def drop_height(item: dict) -> Optional[float]:
    """The EE's height above the item's bottom where the gripper closed; None without the numbers."""
    try:
        grasp, height = item["grasp"], item["height"]
        if grasp["place_top_down"] and height != MISSING:
            return _top_down_pick_height(height, margin=0.0)
        shift = [0.0, 0.0, grasp["alternative_shift"]]
        in_gripper = grasp["object_in_gripper"]["position"]
        numbers = [height, *grasp["tip_position"], *grasp["ee_position"], *in_gripper]
        if MISSING in numbers + grasp["tip_orientation"]:
            return None
        # The item's center in the grasp frame: its gripper pose from the shifted tip
        tip = R.from_quat(grasp["tip_orientation"])
        center_z = grasp["tip_position"][2] + tip.apply(np.add(shift, in_gripper))[2]
        drop = grasp["ee_position"][2] - (center_z - height / 2)
    except (KeyError, TypeError, ValueError):
        return None
    return drop if drop > 0 else None


def record(arm, outcome, log) -> dict:
    """The goal item and the grasp that closed on it; {} without a perception."""
    item = {}
    try:
        if outcome.perceived:
            item = item_record(outcome.object_name, outcome.strategy, outcome.perceived)
            item["grasp"] = executed_grasp(arm, outcome, item)
    except Exception as error:  # noqa: BLE001 - a record never fails a task
        log.warn(f"Item file record incomplete: {error!r}")
    return item


def item_record(name: str, strategy_key: str, perceptions: list) -> dict:
    """The goal item for the item file; measured from the latest generator answer."""
    perceived = perceptions[-1]
    grasps = perceived.grasps
    generated = [p.grasps for p in perceptions if p.grasps is not None]
    measured = (
        dict(zip(generated[-1].measured_names, generated[-1].measured_values))
        if generated
        else {}
    )
    item = {
        "object_name": name,
        "strategy": strategy_key,
        "grasp_class": grasps.grasp_class if grasps is not None else "",
        "deformable": bool(grasps.deformable) if grasps is not None else MISSING,
        "shape": "",
        "height": MISSING,
        "length": MISSING,
        "width": MISSING,
        "radius": MISSING,
        "frame_id": "",
        "center": [MISSING] * 3,
        "yaw": MISSING,
    }
    if perceived.fitted is not None:
        item.update(_fit_fields(perceived.fitted))
    elif perceived.cluster is not None:
        item.update(_cluster_fields(perceived.cluster))
    elif grasps is not None and measured:  # flat, rim, bowl, peak: never fitted
        item.update(_measured_fields(measured, grasps.pose.header.frame_id))
    item["measured"] = measured  # the generator's numbers, by name
    return item


def _fit_fields(fitted) -> dict:
    """The grasp generator's fitted box, cylinder or sphere."""
    d = fitted.dimensions
    if fitted.type == "box":
        size = {"length": d.x, "width": d.y}
    else:  # a cylinder and a sphere keep their radius in x
        size = {"radius": d.x, "width": 2 * d.x}
    p, q = fitted.pose.pose.position, fitted.pose.pose.orientation
    return {
        "shape": fitted.type,
        "height": _fitted_height(fitted),
        **size,
        "frame_id": fitted.pose.header.frame_id,
        "center": [p.x, p.y, p.z],
        "yaw": float(R.from_quat([q.x, q.y, q.z, q.w]).as_euler("xyz")[2]),
    }


def _measured_fields(measured: dict, frame_id: str) -> dict:
    """The generator's measurements where it fits no shape."""
    sizes = ("height", "length", "width", "radius", "yaw")
    return {
        "shape": "measured",
        **{key: measured[key] for key in sizes if key in measured},
        "frame_id": frame_id,
        "center": [measured.get(f"center_{axis}", MISSING) for axis in "xyz"],
    }


def _cluster_fields(cluster) -> dict:
    """Upright fit_box around a GPD or shelf cluster."""
    points = _cloud_points(cluster)
    if not len(points):
        return {}
    center, _, long_axis, short, long = fit_box(points)
    low, high = float(points[:, 2].min()), float(points[:, 2].max())
    return {
        "shape": "cluster",
        "height": high - low,
        "length": float(long),
        "width": float(short),
        "frame_id": cluster.header.frame_id,
        "center": [float(center[0]), float(center[1]), (low + high) / 2],
        "yaw": float(np.arctan2(long_axis[1], long_axis[0])),
    }


def executed_grasp(arm, outcome, item: dict) -> dict:
    """The grasp the gripper closed on, its EE pose, place inputs and the item in the gripper."""
    perceived, grasp_set = outcome.perceived[-1], outcome.grasp_set
    index = outcome.grasp_index
    tip = grasp_set.poses[index]
    ee = outcome.closed_pose if outcome.closed_pose is not None else outcome.pick_pose
    scores = grasp_set.scores
    shift = outcome.grasp_shift
    return {
        "source": grasp_set.source,
        "index": index,
        "score": float(scores[index]) if index < len(scores) else MISSING,
        "approach": _approach(perceived, grasp_set, index),
        "alternative": outcome.grasp_alternative,
        "alternative_shift": shift,
        "frame_id": tip.header.frame_id,
        "tip_position": _position(tip),
        "tip_orientation": _orientation(tip),
        "ee_position": _position(ee) if ee is not None else [MISSING] * 3,
        "ee_orientation": _orientation(ee) if ee is not None else [MISSING] * 4,
        "object_pick_height": outcome.object_pick_height or MISSING,
        "object_height": outcome.object_height or MISSING,
        "place_top_down": outcome.place_top_down,
        "object_in_gripper": _in_gripper(arm, offset_along_approach(tip, shift), item),
    }


def _approach(perceived: Perceived, grasp_set: GraspSet, index: int) -> str:
    """The generator's name for the grasp; GPD and frontal shelf grasps have none."""
    response = perceived.grasps
    if grasp_set.source != "grasp_generator" or not response.approaches:
        return ""
    if perceived.fitted is not None:
        return response.approaches[index]
    return response.approaches[0] + (" rotated 180" if index else "")  # pose and flip


def _in_gripper(arm, tip, item: dict) -> dict:
    """The item's pose in the grasp frame; MISSING without an item pose or TF."""
    missing = {"position": [MISSING] * 3, "orientation": [MISSING] * 4}
    if not item["frame_id"]:
        return missing
    obj = PoseStamped()
    obj.header.frame_id = item["frame_id"]
    p = obj.pose.position
    p.x, p.y, p.z = item["center"]
    set_quaternion(obj, R.from_euler("z", item["yaw"]).as_quat())
    if obj.header.frame_id != tip.header.frame_id:
        obj = arm.to_frame(obj, tip.header.frame_id)
        if obj is None:
            return missing
    to_gripper = R.from_quat(_orientation(tip)).inv()
    offset = np.array(_position(obj)) - _position(tip)
    turn = (to_gripper * R.from_quat(_orientation(obj))).as_quat()
    turn = -turn if turn[3] < 0 else turn  # q and -q are the same turn: keep w >= 0
    return {"position": to_gripper.apply(offset).tolist(), "orientation": turn.tolist()}


def _position(pose) -> list:
    p = pose.pose.position
    return [p.x, p.y, p.z]


def _orientation(pose) -> list:
    q = pose.pose.orientation
    return [q.x, q.y, q.z, q.w]


def _write(path: str, item: dict, log) -> None:
    """Replace the item file; {} wipes it."""
    try:
        tmp = f"{path}.tmp"
        Path(tmp).write_text(json.dumps(item, indent=2))
        os.replace(tmp, path)  # a reader never sees a half-written file
    except OSError as error:
        log.warn(f"Could not write the item file {path}: {error}")
