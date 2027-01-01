# ZED CAMERA TOPICS
CAMERA_TOPIC = "/zed/zed_node/rgb/color/rect/image"
DEPTH_IMAGE_TOPIC = "/zed/zed_node/depth/depth_registered"
CAMERA_INFO_TOPIC = "/zed/zed_node/depth/camera_info"

# Activate this if you want to used the image of the ZED in the simulation
# CAMERA_TOPIC = "/zed/image_raw"
# DEPTH_IMAGE_TOPIC = "/zed/depth/image_raw"
# CAMERA_INFO_TOPIC = "/zed/depth/camera_info"

# ZED CAMERA FRAME
CAMERA_FRAME = "zed_left_camera_frame_optical"
RIGHT_CAMERA_FRAME = "zed_right_camera_frame_optical"

# FIXED REALSENSE D435 (depth in meters and aligned to color, like the ZED)
REALSENSE_CAMERA_TOPIC = "/realsense/realsense_node/color/image_raw"
REALSENSE_DEPTH_IMAGE_TOPIC = "/realsense/realsense_node/depth/depth_registered"
REALSENSE_CAMERA_INFO_TOPIC = (
    "/realsense/realsense_node/aligned_depth_to_color/camera_info"
)
REALSENSE_CAMERA_FRAME = "realsense_color_optical_frame"

# OBJECT 2D TOPICS
DETECTIONS_TOPIC = "/vision/detections"
DETECTIONS_IMAGE_TOPIC = "/vision/detections_image"
DETECTIONS_POSES_TOPIC = "/vision/detection_poses"
DETECTIONS_3D_TOPIC = "/vision/detections_3d"

# ZERO SHOT OBJECT DETECTOR TOPICS
ZERO_SHOT_DETECTIONS_TOPIC = "/vision/zero_shot_detections"
ZERO_SHOT_DETECTIONS_IMAGE_TOPIC = "/vision/zero_shot_detections_image"
ZERO_SHOT_DETECTIONS_POSES_TOPIC = "/vision/zero_shot_detections_poses"
ZERO_SHOT_DETECTIONS_3D_TOPIC = "/vision/zero_shot_detections_3d"
ZERO_SHOT_DETECTIONS_ACTIVE_TOPIC = "/vision/zero_shot_detections_active"
SET_DETECTOR_CLASSES_SERVICE = "/vision/set_detector_classes"

# EMBEDDING GALLERY OBJECT DETECTOR TOPICS
GALLERY_DETECTIONS_TOPIC = "/vision/gallery_detections"
GALLERY_DETECTIONS_IMAGE_TOPIC = "/vision/gallery_detections_image"
GALLERY_DETECTIONS_POSES_TOPIC = "/vision/gallery_detections_poses"
GALLERY_DETECTIONS_3D_TOPIC = "/vision/gallery_detections_3d"
GALLERY_DETECTIONS_ACTIVE_TOPIC = "/vision/gallery_detections_active"
GALLERY_DETECTOR_ACTIVE_TOPIC = "/vision/gallery_detector/active"
DETECTIONS_ACTIVE_TOPIC = "asd"
DEBUG_IMAGE_TOPIC = "asd"
ZERO_SHOT_DEFAULT_CLASSES = [
    # "transparent_box",
    # "red_cloth",
    "black_trashcan",
    # "yellow_cloth",
    "red_plate",
    "red_bowl",
    "plate",
    "bowl",
    # "handbag",
    # "bag",
    # "backpack",
    # "tote_bag",
    "handle",
    "spoon",
    "fork",
    "knife",
    # "whiteBaseball",
    # "apple",
    # "cup",
    # "plate",
    # "yellow_mustard_container",
    # "apple",
    # "blue_tuna_can",
    # "soup_can",
    # "neon_ball",
    # "squash",
    # "banana",
    # "soap",
    # "rubikCube",
    # "coke_bottle",
    # "yellow_bowl",
    # "apple",
    # "fanta_can",
    # "orange",
    # "cup",
]
TRASH_SERVICE_CATEGORY = "/vision/set_trash_category"
TRASHCAN_SERVICE = "vision/trashcan_detect"

CUSTOMER = "/vision/customer"
GET_CUSTOMER_TOPIC = "/vision/get_customer"
CUSTOMER_TABLES_TOPIC = "/vision/customer_tables"
RESTAURANT_TABLES_TOPIC = "/vision/restaurant_tables"
ZERO_SHOT_MODEL = "yoloe-11l-seg.pt"

# LOCAL CAMERA TOPICS
LOCAL_CAMERA_TOPIC = "/vision/local_rbg_image"

# OBJECT DETECTION HANDLER TOPICS
DETECTION_HANDLER_TOPIC_SRV = "/vision/detection_handler"

# Tracker node
SET_TARGET_TOPIC = "/vision/set_tracking_target"
SET_TARGET_BY_TOPIC = "/vision/set_tracking_target_by"
RESULTS_TOPIC = "/vision/tracking_results"
TRACKER_IMAGE_TOPIC = "/vision/tracker_image"
CENTROID_TOPIC = "/vision/tracker_centroid"
IS_TRACKING_TOPIC = "/vision/is_tracking"
FLIP_TRACKER_TOPIC = "/vision/tracking/flip_image"

# Pointing
POINTING_OBJECT_SERVICE = "/vision/pointing_object_service"
POINTING_DETECTION_IMAGE_TOPIC = "/vision/pointing_detection_image"
SET_POINTING_OBJECT_CLASSES_SERVICE = "/vision/set_pointing_object_classes"

# Moondream
BEVERAGE_TOPIC = "/vision/beverage_location"
# PERSON_DESCRIPTION_TOPIC = "/vision/person_description"
PERSON_POSTURE_TOPIC = "/vision/person_posture"
QUERY_TOPIC = "/vision/query"
PERSON_POSTURE_TOPIC = "/vision/person_posture"
CROP_QUERY_TOPIC = "/vision/crop_query"
LFM_CROP_QUERY_TOPIC = "/vision/lfm_crop_query"
OBJECT_POINTS_TOPIC = "/vision/object_points"
MOONDREAM_DETECTION_TOPIC = "/vision/moondream_detection"

# Face recognition
SAVE_NAME_TOPIC = "/vision/new_name"
FOLLOW_TOPIC = "/vision/follow_face"
PERSON_LIST_TOPIC = "/vision/person_list"
PERSON_NAME_TOPIC = "/vision/person_detected_name"
FACE_RECOGNITION_IMAGE = "/vision/face_recognition_image"
FOLLOW_BY_TOPIC = "/vision/follow_by_name"

# Camera orientation (centralized flip/rotation handling)
IMAGE_ORIENTED_TOPIC = "/vision/camera/image_oriented"
CAMERA_ROTATION_TOPIC = "/vision/camera/rotation"

# HRIC commands node
CHECK_PERSON_TOPIC = "/vision/hric/detect_person"
FIND_SEAT_TOPIC = "/vision/hric/find_seat"
IMAGE_TOPIC_HRIC = "/vision/hric/img_person_detecion"
DETECT_HAND_SERVICE = "/vision/hric/detect_hand"

# GPSR commands node
COUNT_BY_COLOR_TOPIC = "/vision/gpsr/count_by_color"
COUNT_BY_CLOTHES_TOPIC = "/vision/gpsr/count_by_clothes"
COUNT_BY_PERSON_TOPIC = "/vision/gpsr/count_by_person"
COUNT_BY_OBJECTS_TOPIC = "/vision/gpsr/count_by_objects"
COUNT_BY_POSE_TOPIC = "/vision/gpsr/count_by_pose"
COUNT_BY_GESTURE_TOPIC = "/vision/gpsr/count_by_gesture"
IMAGE_TOPIC = "/vision/gpsr/img_detection"
POSE_GESTURE_TOPIC = "/vision/gpsr/pose_gesture_detection"
READ_QR_TOPIC = "/vision/gpsr/read_qr"

# Storing Groceries Commands node
SHELF_DETECTION_TOPIC = "/vision/storing_grocPeries/shelf_detection"

# Person inside a room
PERSON_POINT_TOPIC = "/vision/person_inside_point"

# Show detection topic
SHOW_DETECTION_TOPIC = "/vision/show_detection"

# Yolo detection node
YOLO_DETECTION_TOPIC = "/vision/yolo_detect"
YOLO_DETECTIONS_PUBLISHER_TOPIC = "/vision/yolo_detections_image"

# Shared pose model (ObjectDetect2D)
POSE_DETECTION_SERVICE = "/vision/pose/detect"

# T-shirt keypoints (weights go in docker/vision/trt_cache)
TSHIRT_KEYPOINTS_IMAGE_TOPIC = "/vision/tshirt_keypoints_image"
TSHIRT_KEYPOINTS_MODEL = "tshirt_keypoints_7tb7b4bv.pt"

# Chair removal
CHAIRS_TO_REMOVE_SERVICE = "/vision/chairs_to_remove"
CHAIR_REMOVAL_IMAGE_TOPIC = "/vision/chair_removal_image"

# Talking detection node
IS_TALKING_TOPIC = "/vision/is_talking"
TALKING_MESSAGE = "TALKING"
SILENT_MESSAGE = "SILENT"

# MediaPipe face landmarker
FACE_LANDMARKER_MODEL = "face_landmarker.task"

# Face landmark indices used for the mouth ratio
UPPER_LIP_LANDMARK = 13
LOWER_LIP_LANDMARK = 14
LEFT_MOUTH_LANDMARK = 61
RIGHT_MOUTH_LANDMARK = 291

# Talking detection tuning (MouthActivity, tuned for crops at TALKING_CROP_HZ)
TALKING_HISTORY_FRAMES = 8
TALKING_SMOOTHING_WINDOW = 2
TALKING_MIN_DELTA = 0.015
TALKING_MIN_MEAN_DELTA = 0.015
TALKING_DIRECTION_CHANGE_THRESHOLD = 2
TALKING_DEBOUNCE_ON_FRAMES = 3
TALKING_DEBOUNCE_OFF_FRAMES = 5
TALKING_RATIO_CEILING = 0.3
TALKING_MAX_MISSED_FRAMES = 3

# face_recognition -> is_talking requests
FACE_RECOGNITION_HZ = 5  # InsightFace detections per second
TALKING_CROP_HZ = 10  # face crops per second, cut from the last detected boxes
TALKING_REQUEST_FRAMES = 20  # crops per request: one answer every 2 s per face
TALKING_MIN_FACE_WIDTH = 30  # px; smaller (background) faces are skipped
TALKING_CROP_MARGIN = 0.25
TALKING_CROP_MAX_SIZE = 192  # px; keeps a request under the 8 MB iceoryx chunk
TALKING_TRACK_GAP_SEC = 1.0  # a face undetected this long is dropped
IS_TALKING_TIMEOUT = 5.0

# Dishwasher model
DISHWASHER_LAYOUT_DETECTION_TOPIC = "/vision/dishwasher/layout_detection"
DISHWASHER_RACK_DETECTION_TOPIC = "/vision/dishwasher/rack_detection"
DISHWASHER_TABLET_DETECTION_TOPIC = "/vision/dishwasher/tablet_detection"
DISHWASHER_DEBUG_IMAGE_TOPIC = "/vision/dishwasher/debug_image"

# Semantic mapping
EMBED_TEXT_SERVICE = "/vision/embed_text"
EMBED_CROPS_SERVICE = "/vision/embed_crops"

CLIP_EMBEDDING_MODEL = "clip:ViT-B/32"
FINALS_BUFFER_SECONDS = 3
FINALS_BUFFER_MAX_FRAMES = 150  # safety cap: ZED can publish up to ~30 fps
