#!/bin/bash
# Label new T-shirt photos on your laptop, then train on the Orin, in one line:
#   vision/scripts/train_tshirt.sh orin@<host>                     # live RealSense
#   vision/scripts/train_tshirt.sh orin@<host> <folder or rosbag>  # asks for the points of the new images
#   vision/scripts/train_tshirt.sh orin@<host> <labelled folder>   # has a train.json: trains right away
# In the window, q starts the training; Ctrl+C here cancels. More options go last, e.g. --name mine --epochs 10
set -e

HOST=$1
[[ $HOST == *@* ]] || { sed -n '2,6s/^# //p' "$0"; exit 1; }
shift
SOURCE=$HOST
if [[ $# -gt 0 && $1 != --* ]]; then
    SOURCE=$(realpath -e "$1")
    shift
fi
cd "$(dirname "$0")/../.."
DATA=vision/datasets/tshirt_keypoints
TRAINER=vision/scripts/train_tshirt_keypoints.py

# One login for everything, closed at the end
SSH="ssh -oControlMaster=auto -oControlPath=~/.ssh/tshirt-%C -oControlPersist=2h"
trap '$SSH -O exit "$HOST" 2>/dev/null' EXIT
REPO=$($SSH "$HOST" "docker exec home2-vision test -f /workspace/src/$TRAINER && docker inspect home2-vision --format '{{range .Mounts}}{{if eq .Destination \"/workspace/src\"}}{{.Source}}{{end}}{{end}}'") ||
    { echo "On $HOST, home2-vision must be running from a checkout that has $TRAINER"; exit 1; }

PHOTOS=own
if [ -f "$SOURCE/train.json" ]; then
    PHOTOS=$(basename "$SOURCE")
else
    [ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash # to read rosbags
    /usr/bin/python3 vision/scripts/label_tshirt_keypoints.py "$SOURCE"
fi
# Only sends what the Orin does not have yet
rsync -aR --no-implied-dirs -e "$SSH" "$DATA" docker/vision/trt_cache/tshirt_keypoints_7tb7b4bv.pt "$HOST:$REPO/"
[ "$PHOTOS" = own ] || rsync -a -e "$SSH" "$SOURCE" "$HOST:$REPO/$DATA/"
$SSH -t "$HOST" "docker exec -it home2-vision python3 /workspace/src/$TRAINER $(printf '%q ' --photos "$PHOTOS" --name "$(date +%m%d_%H%M)" "$@")"
