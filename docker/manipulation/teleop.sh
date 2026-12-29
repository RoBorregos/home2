#!/bin/bash
# Xbox teleop, run inside the manipulation container by: ./run.sh manipulation --teleop
TELEOP=/workspace/src/manipulation/packages/ufactory_teleop

# grep over /proc because the image may lack pgrep; [r] keeps grep from matching itself
if grep -qsa '[r]os2_control_node' /proc/[0-9]*/cmdline; then
    echo "The arm driver is running: stop the manipulation launch first"
    exit 1
fi
if ! python3 -c "import xarm, evdev"; then
    echo "Missing teleop dependencies: run ./run.sh manipulation --build-image"
    exit 1
fi
# USB gamepads only; a Bluetooth one needs: sudo chmod a+rw /dev/input/eventX
sudo -n chmod a+rw /dev/input/by-id/*-event-joystick 2>/dev/null

cd "$TELEOP/xbox_teleop" || exit 1
PYTHONPATH="$TELEOP/src:$PYTHONPATH" exec python3 uf_robot_xbox_teleop.py -c config/frida_xbox_teleop.yaml
