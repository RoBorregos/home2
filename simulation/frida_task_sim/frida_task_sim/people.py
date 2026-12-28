"""People as visual-only primitives: the lidar and the cameras see visuals."""

import math

COLOURS = {
    "red": (0.85, 0.10, 0.10),
    "blue": (0.10, 0.25, 0.85),
    "green": (0.10, 0.65, 0.20),
    "yellow": (0.95, 0.85, 0.10),
    "purple": (0.55, 0.20, 0.70),
    "orange": (0.95, 0.50, 0.10),
}
SKIN = (0.90, 0.72, 0.60)
HEAD_Z = 1.55
# Centre of a standing person's bounding box
BODY_Z = 0.85
# Free space a moving person needs around them (m)
SHOULDER = 0.2
# How far past the gaze limit a guest moves (deg) and the time to go and come back (s)
SWAY_MARGIN, SWAY_PERIOD = 5.0, 20.0
# Side step of guests who share a conversation, already too far apart for a still camera (m)
SHARED_SWAY = 0.12


def sway_reach(distance: float, gaze_angle: float) -> float:
    """Side step (m) that takes a guest at some distance out of the gaze limit."""
    return distance * math.tan(math.radians(gaze_angle + SWAY_MARGIN))


def sway(reach: float, seconds: float) -> float:
    """Side offset of a guest after moving for some seconds."""
    return reach * math.sin(2 * math.pi * seconds / SWAY_PERIOD)


def _visual(name: str, pose: str, geometry: str, rgb) -> str:
    colour = f"{rgb[0]} {rgb[1]} {rgb[2]} 1"
    return f"""        <visual name="{name}">
          <pose>{pose}</pose>
          <geometry>{geometry}</geometry>
          <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>
        </visual>
"""


def person_sdf(person: dict) -> str:
    """Static figure with a coloured body, one arm up when the person asks for attention."""
    x, y, yaw = person["pose"]
    parts = _visual(
        "body",
        "0 0 0.70 0 0 0",
        "<cylinder><radius>0.17</radius><length>1.40</length></cylinder>",
        COLOURS[person["colour"]],
    )
    parts += _visual(
        "head",
        f"0 0 {HEAD_Z} 0 0 0",
        "<sphere><radius>0.11</radius></sphere>",
        SKIN,
    )
    arm_z = 1.60 if person.get("cue") else 1.05
    side = 0.22 if person.get("cue") == "raising_left_arm" else -0.22
    parts += _visual(
        "arm",
        f"0 {side} {arm_z} 0 0 0",
        "<box><size>0.07 0.07 0.55</size></box>",
        SKIN,
    )
    return f"""    <model name="{person["id"]}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose>
      <link name="link">
{parts}      </link>
    </model>
"""
