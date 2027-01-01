#!/bin/bash
source ../../lib.sh

#_________________________ARGUMENTS_________________________

ARGS=("$@")  # Save all arguments in an array
TASK=${ARGS[0]}
ENV_TYPE="${*: -1}"

COMPOSE="docker-compose-${ENV_TYPE}.yaml"
parse_common_flags "$COMPOSE" "${ARGS[@]}"

#_________________________SETUP_________________________

setup_common_env "manipulation"

#_________________________RUN_________________________


SOURCE_ROS="source /opt/ros/jazzy/setup.bash"
SOURCE_INTERFACES="if [ -f frida_interfaces_cache/install/local_setup.bash ]; then source frida_interfaces_cache/install/local_setup.bash; fi"
GPD_SETUP=". /home/ros/setup_gpd.sh"
GPD_EXPORT="export GPD_INSTALL_DIR=/workspace/install/gpd"
SOURCE="if [ -f install/setup.bash ]; then source install/setup.bash; fi"
COLCON="colcon build --symlink-install --packages-up-to manipulation_general xarm6_ikfast_plugin xarm_utils frida_description frida_il --packages-ignore realsense_gazebo_plugin xarm_gazebo frida_interfaces"
CYCLONE_SOURCE="source /usr/local/bin/cyclonedds_setup.sh"
# Build VAMP's _core_ext.*.so if missing (~1s no-op when already built); the normal colcon build above doesn't produce it.
# Non-fatal: keep going on failure since the plugin's OMPL fallback works without VAMP.
VAMP_SETUP="(bash /workspace/src/docker/manipulation/setup_vamp.sh || echo '[WARN] VAMP setup failed — vamp planning unavailable, OMPL fallback still works')"

# --il builds itself when a pull brought launch or web files that are not installed yet
if [ "$TASK" == "--il" ]; then
    for file in ../../manipulation/packages/frida_il/{launch,web}/*.*; do
        # -L: the installed links point to paths inside the container
        [ -L "install/frida_il/share/frida_il/${file#*/frida_il/}" ] || BUILD="true"
    done
fi

if [ "$BUILD" == "true" ]; then
    SETUP="$GPD_SETUP && $GPD_EXPORT && $SOURCE_ROS && $SOURCE_INTERFACES &&  $CYCLONE_SOURCE && $COLCON && $SOURCE"
else
    SETUP="$GPD_SETUP && $GPD_EXPORT && $SOURCE_ROS && $SOURCE_INTERFACES && $SOURCE &&  $CYCLONE_SOURCE"
fi

case $TASK in
    "--hric"|"--safety"|"--finals")
        RUN="ros2 launch manipulation_general hric.launch.py"
        ;;
    "--carry")
        RUN="ros2 launch manipulation_general carry.launch.py"
        ;;
    "--gpsr")
        RUN="ros2 launch manipulation_general gpsr.launch.py"
        ;;
    "--ppc"|"--dlc")
        RUN="ros2 launch manipulation_general ppc.launch.py"
        ;;
    "--restaurant")
        RUN="ros2 launch manipulation_general restaurant.launch.py"
        ;;
    "--il")
        # Logs in the mounted log/ so they outlive the container
        RUN="ROS_LOG_DIR=/workspace/log/il ros2 launch frida_il il.launch.py"
        if [[ " ${ARGS[*]} " == *" --xbox "* ]]; then
            TASK="--teleop"  # needs a terminal of its own, see below
            RUN="ROS_LOG_DIR=/workspace/log/il bash /workspace/src/docker/manipulation/teleop.sh ros2 launch frida_il il.launch.py xbox:=true"
        fi
        ;;
    "--teleop")
        RUN="bash /workspace/src/docker/manipulation/teleop.sh"
        ;;
    *)
        RUN="bash"
        ;;
esac

COMMAND="$SETUP && $RUN"

if [ "$UPLOAD_IMAGE" == "true" ]; then
  echo "Uploading manipulation image to DockerHub (env: ${ENV_TYPE})..."
  ensure_and_upload_image "roborregos/home2:manipulation-${ENV_TYPE}" "$COMPOSE"
fi

if [ "$TASK" = "--teleop" ] || { [ "$RUN" = "bash" ] && [ -z "$DETACHED" ]; }; then
    ALREADY_RUNNING=$(docker ps -q -f name="manipulation")
    if [ -z "$ALREADY_RUNNING" ] || [ -n "$BUILD_IMAGE" ]; then
        docker compose -f "$COMPOSE" up -d $BUILD_IMAGE
    fi
    docker compose -f "$COMPOSE" exec manipulation bash -c "$COMMAND"
else
    add_or_update_variable .env "COMMAND" "$COMMAND"
    docker compose -f "$COMPOSE" up $DETACHED $BUILD_IMAGE
fi
