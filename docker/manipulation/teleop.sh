#!/bin/bash
# Xbox teleop, run inside the manipulation container by: ./run.sh manipulation --teleop
PACKAGES=/workspace/src/manipulation/packages

if ! python3 -c "import evdev, inputs"; then
    echo "Missing teleop dependencies: run ./run.sh manipulation --build-image"
    exit 1
fi
# USB gamepads only; a Bluetooth one needs: sudo chmod a+rw /dev/input/eventX
sudo -n chmod a+rw /dev/input/by-id/*-event-joystick 2>/dev/null

# grep over /proc because the image may lack pgrep; [r] keeps grep from matching itself
if ! grep -qsa '[r]os2_control_node' /proc/[0-9]*/cmdline; then
    echo "Starting the arm driver (log: /tmp/teleop_driver.log)"
    # Own session: Ctrl+C must reach the teleop first, it stops the arm through the driver
    setsid ros2 launch arm_pkg frida_moveit_config.launch.py show_rviz:=false >/tmp/teleop_driver.log 2>&1 &
    DRIVER=$!
    trap 'kill -- -$DRIVER; wait $DRIVER' EXIT
fi
trap : INT TERM HUP # bash outlives the teleop to close the driver

PYTHONPATH="$PACKAGES/ufactory_teleop/src:$PYTHONPATH" python3 "$PACKAGES/frida_motion_planning/examples/xbox_teleop.py"
