import os

FRONT_STARE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -45.0,
        "joint3": -90.0,
        "joint4": 0.0,
        "joint5": 0.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

FRONT_LOW_STARE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -45.0,
        "joint3": -90.0,
        "joint4": 0.0,
        "joint5": 35.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

FRONT_STARE_CARRY_BAG = {
    "joints": {
        "joint1": -90.0,
        "joint2": -42.9,
        "joint3": -118.6,
        "joint4": 0.0,
        "joint5": 122.3,
        "joint6": -134.9,
    },
    "degrees": True,
}

TABLE_STARE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -80.0,
        "joint3": -70.0,
        "joint4": 0.0,
        "joint5": 50.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

TAKE_OBJECT = {
    "joints": {
        "joint1": -90.0,
        "joint2": -35.0,
        "joint3": -35.0,
        "joint4": 0.0,
        "joint5": 26.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

RECEIVE_OBJECT = {
    "joints": {
        "joint1": -1.6047106981277466,
        "joint2": -1.1695280075073242,
        "joint3": -0.5476177334785461,
        "joint4": 0.013918958604335785,
        "joint5": 0.04733673110604286,
        "joint6": 0.7352485060691833,
    },
    "degrees": False,
}

PICK_STARE_AT_TABLE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -10.0,
        "joint3": -170.0,
        "joint4": 0.0,
        "joint5": 100.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

# Creditos a dominguez


NAV_POSE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -70.0,
        "joint3": -45.0,
        "joint4": 0,
        "joint5": 10.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

NAV_CARRY_BAG_POSE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -42.7,
        "joint3": -68.2,
        "joint4": 0.0,
        "joint5": 115.0,
        "joint6": -138.1,
    },
    "degrees": True,
}

CARRY_POSE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -70.0,
        "joint3": -47.0,
        "joint4": 0,
        "joint5": -12.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

PLACE_FLOOR_LEFT = {
    "joints": {
        "joint1": 3.2,
        "joint2": 96.4,
        "joint3": -110.1,
        "joint4": -171.1,
        "joint5": -11.8,
        "joint6": 43.3,
    },
    "degrees": True,
}

PLACE_FLOOR_RIGHT = {
    "joints": {
        "joint1": 182.9,
        "joint2": 97.6,
        "joint3": -103.3,
        "joint4": -171,
        "joint5": 4.8,
        "joint6": 43.4,
    },
    "degrees": True,
}

HAND_BAG_POSE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -87.2,
        "joint3": -108.5,
        "joint4": 0.0,
        "joint5": 68.5,
        "joint6": 45.0,
    },
    "degrees": True,
}

SCAN_FLOOR_CARRY_BAG_POSE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -21.0,
        "joint3": -94.0,
        "joint4": -1.5,
        "joint5": 137.0,
        "joint6": -137.0,
    },
    "degrees": True,
}

LOOK_SIDE_STARE = {
    "joints": {
        "joint1": -180.0,
        "joint2": -70.0,
        "joint3": -45.0,
        "joint4": 0.0,
        "joint5": 30.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

# Intermediate waypoint between the deep-in-basket peak grasp and look_side_stare
LOOK_SIDE_LOW_STARE = {
    "joints": {
        "joint1": -180.0,
        "joint2": 13.0,
        "joint3": -47.0,
        "joint4": 0.0,
        "joint5": 30.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

# Shelf survey (sim, shelf 15-20 cm away): HIGH sees the upper boards and the underside of
# one above the camera; LOW sees the low compartments. See manipulation/packages/pick_and_place/SHELF.md.
SHELF_SURVEY_HIGH = {
    "joints": {
        "joint1": -90.0,
        "joint2": -45.0,
        "joint3": -90.0,
        "joint4": 0.0,
        "joint5": 20.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

SHELF_SURVEY_LOW = {
    "joints": {
        "joint1": -90.0,
        "joint2": -105.0,
        "joint3": 0.0,
        "joint4": 0.0,
        "joint5": 15.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

XARM_CONFIGURATIONS = {
    "front_stare": FRONT_STARE,
    "front_low_stare": FRONT_LOW_STARE,
    "front_stare_carry_bag": FRONT_STARE_CARRY_BAG,
    "table_stare": TABLE_STARE,
    "take_object": TAKE_OBJECT,
    "receive_object": RECEIVE_OBJECT,
    "pick_stare_at_table": PICK_STARE_AT_TABLE,
    "nav_pose": NAV_POSE,
    "nav_carry_bag_pose": NAV_CARRY_BAG_POSE,
    "carry_pose": CARRY_POSE,
    "place_floor_right": PLACE_FLOOR_RIGHT,
    "place_floor_left": PLACE_FLOOR_LEFT,
    "hand_bag_pose": HAND_BAG_POSE,
    "scan_floor_carry_bag_pose": SCAN_FLOOR_CARRY_BAG_POSE,
    "look_side_stare": LOOK_SIDE_STARE,
    "look_side_low_stare": LOOK_SIDE_LOW_STARE,
    "shelf_survey_high": SHELF_SURVEY_HIGH,
    "shelf_survey_low": SHELF_SURVEY_LOW,
}

# 45 deg arm wedge (FRIDA_ARM_WEDGE=true, see urdf/omnibase/round_base.xacro). Every pose
# above has one below.
WEDGE_TABLE_STARE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -106.0,
        "joint3": -106.0,
        "joint4": 0.0,
        "joint5": 77.4,
        "joint6": 45.0,
    },
    "degrees": True,
}

WEDGE_FLOOR_STARE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -50.0,
        "joint3": -20.0,
        "joint4": 0.0,
        "joint5": -20.3,
        "joint6": 45.0,
    },
    "degrees": True,
}

# Same tool and camera angles as NAV_POSE, 4 cm further forward and 9 cm higher
WEDGE_NAV_POSE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -112.0,
        "joint3": -76.0,
        "joint4": 0.0,
        "joint5": 38.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

# Shelf front about 0.70 m from base_link: camera 1.44 m high, 23 degrees down
WEDGE_SHELF_SURVEY_HIGH = {
    "joints": {
        "joint1": -90.0,
        "joint2": -75.0,
        "joint3": -150.0,
        "joint4": 0.0,
        "joint5": 68.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

# Camera 1.10 m high, 48 degrees down
WEDGE_SHELF_SURVEY_LOW = {
    "joints": {
        "joint1": -90.0,
        "joint2": -112.0,
        "joint3": -43.0,
        "joint4": 0.0,
        "joint5": 23.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

# Forearm vertical, so joint4 pans the camera level (pipelines/follow.py)
WEDGE_FOLLOW_POSE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -107.5,
        "joint3": -117.5,
        "joint4": 0.0,
        "joint5": 50.8,
        "joint6": 45.0,
    },
    "degrees": True,
}

# Same arm, camera angle of FRONT_LOW_STARE
WEDGE_FOLLOW_LOW_POSE = {
    "joints": {**WEDGE_FOLLOW_POSE["joints"], "joint5": 80.0},
    "degrees": True,
}

# Bag poses: same camera angles as the ones without the wedge, far enough forward that a
# 34 cm bag hangs clear of the arm
WEDGE_HAND_BAG_POSE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -108.0,
        "joint3": -165.0,
        "joint4": 0.0,
        "joint5": 101.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

WEDGE_NAV_CARRY_BAG_POSE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -74.0,
        "joint3": -104.0,
        "joint4": 0.0,
        "joint5": 137.0,
        "joint6": -135.0,
    },
    "degrees": True,
}

WEDGE_SCAN_FLOOR_CARRY_BAG_POSE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -70.0,
        "joint3": -96.0,
        "joint4": 0.0,
        "joint5": 143.0,
        "joint6": -135.0,
    },
    "degrees": True,
}

# The bag needs the forearm tilted, so joint4 rolls the camera 18 deg at a 45 deg pan
WEDGE_FRONT_STARE_CARRY_BAG = {
    "joints": {
        "joint1": -90.0,
        "joint2": -72.0,
        "joint3": -126.0,
        "joint4": 0.0,
        "joint5": 113.0,
        "joint6": -135.0,
    },
    "degrees": True,
}

# Looks at 0.70 m from base_link on a 0.75 m table, where the tilted arm picks best
WEDGE_PICK_STARE_AT_TABLE = {
    "joints": {
        "joint1": -90.0,
        "joint2": -76.0,
        "joint3": -132.0,
        "joint4": 0.0,
        "joint5": 84.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

# Handing poses: same tool angles as without the wedge, about 11 cm further forward
WEDGE_TAKE_OBJECT = {
    "joints": {
        "joint1": -90.0,
        "joint2": -92.0,
        "joint3": -32.0,
        "joint4": 0.0,
        "joint5": 36.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

WEDGE_RECEIVE_OBJECT = {
    "joints": {
        "joint1": -90.0,
        "joint2": -108.0,
        "joint3": -60.0,
        "joint4": 0.0,
        "joint5": 28.0,
        "joint6": 45.0,
    },
    "degrees": True,
}

# Right side: same camera angle, 24 cm further forward; turns the wrist, not joint1
WEDGE_LOOK_SIDE_STARE = {
    "joints": {
        "joint1": -85.0,
        "joint2": -94.0,
        "joint3": -85.0,
        "joint4": -91.0,
        "joint5": 94.0,
        "joint6": 90.0,
    },
    "degrees": True,
}

# Same place beside the robot as without the wedge. Joint1 swings the elbow over the front:
# with a table there, its edge must be 0.42 m or more from base_link
WEDGE_LOOK_SIDE_LOW_STARE = {
    "joints": {
        "joint1": -195.0,
        "joint2": 31.0,
        "joint3": -59.0,
        "joint4": 58.0,
        "joint5": 55.0,
        "joint6": -14.0,
    },
    "degrees": True,
}

# Gripper 35-48 cm in front of the base at 0.7 m: a table right in front blocks both sides.
WEDGE_PLACE_FLOOR_LEFT_WAYPOINT = {
    "joints": {
        "joint1": -25.0,
        "joint2": -36.0,
        "joint3": -9.0,
        "joint4": -99.0,
        "joint5": 119.0,
        "joint6": -44.0,
    },
    "degrees": True,
}

# Gripper straight down, fingertips 12 cm above the floor and 43 cm from the base centre.
WEDGE_PLACE_FLOOR_LEFT = {
    "joints": {
        "joint1": -34.7,
        "joint2": 79.0,
        "joint3": -98.3,
        "joint4": -104.2,
        "joint5": 36.8,
        "joint6": -71.9,
    },
    "degrees": True,
}

WEDGE_PLACE_FLOOR_RIGHT_WAYPOINT = {
    "joints": {
        "joint1": -144.0,
        "joint2": -35.0,
        "joint3": -29.0,
        "joint4": 79.0,
        "joint5": 99.0,
        "joint6": -45.0,
    },
    "degrees": True,
}

WEDGE_PLACE_FLOOR_RIGHT = {
    "joints": {
        "joint1": -145.9,
        "joint2": 79.8,
        "joint3": -100.1,
        "joint4": 102.3,
        "joint5": 36.8,
        "joint6": -16.4,
    },
    "degrees": True,
}

ARM_WEDGE = os.environ.get("FRIDA_ARM_WEDGE") == "true"
if ARM_WEDGE:
    XARM_CONFIGURATIONS["front_stare"] = WEDGE_FOLLOW_POSE
    XARM_CONFIGURATIONS["carry_pose"] = WEDGE_FOLLOW_POSE
    XARM_CONFIGURATIONS["front_low_stare"] = WEDGE_FOLLOW_LOW_POSE
    XARM_CONFIGURATIONS["front_stare_carry_bag"] = WEDGE_FRONT_STARE_CARRY_BAG
    XARM_CONFIGURATIONS["hand_bag_pose"] = WEDGE_HAND_BAG_POSE
    XARM_CONFIGURATIONS["nav_carry_bag_pose"] = WEDGE_NAV_CARRY_BAG_POSE
    XARM_CONFIGURATIONS["scan_floor_carry_bag_pose"] = WEDGE_SCAN_FLOOR_CARRY_BAG_POSE
    XARM_CONFIGURATIONS["table_stare"] = WEDGE_TABLE_STARE
    XARM_CONFIGURATIONS["floor_stare"] = WEDGE_FLOOR_STARE
    XARM_CONFIGURATIONS["nav_pose"] = WEDGE_NAV_POSE
    XARM_CONFIGURATIONS["pick_stare_at_table"] = WEDGE_PICK_STARE_AT_TABLE
    XARM_CONFIGURATIONS["take_object"] = WEDGE_TAKE_OBJECT
    XARM_CONFIGURATIONS["receive_object"] = WEDGE_RECEIVE_OBJECT
    XARM_CONFIGURATIONS["look_side_stare"] = WEDGE_LOOK_SIDE_STARE
    XARM_CONFIGURATIONS["look_side_low_stare"] = WEDGE_LOOK_SIDE_LOW_STARE
    XARM_CONFIGURATIONS["shelf_survey_high"] = WEDGE_SHELF_SURVEY_HIGH
    XARM_CONFIGURATIONS["shelf_survey_low"] = WEDGE_SHELF_SURVEY_LOW
    XARM_CONFIGURATIONS["place_floor_left_waypoint"] = WEDGE_PLACE_FLOOR_LEFT_WAYPOINT
    XARM_CONFIGURATIONS["place_floor_left"] = WEDGE_PLACE_FLOOR_LEFT
    XARM_CONFIGURATIONS["place_floor_right_waypoint"] = WEDGE_PLACE_FLOOR_RIGHT_WAYPOINT
    XARM_CONFIGURATIONS["place_floor_right"] = WEDGE_PLACE_FLOOR_RIGHT
