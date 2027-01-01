#!/bin/bash
source ../../lib.sh

ARGS=("$@")
ENV_TYPE="${*: -1}"

BUILD_IMAGE=""
DETACHED=""

#_________________________SETUP_________________________

echo "" > .env
add_or_update_variable .env "CYCLONE_INTERFACE" "$(resolve_cyclone_interface)"
add_or_update_variable .env "LOCAL_USER_ID" "$(id -u)"
add_or_update_variable .env "LOCAL_GROUP_ID" "$(id -g)"

#_________________________ARGUMENTS_________________________

for arg in "${ARGS[@]}"; do
    case $arg in
    "-d")
        DETACHED="-d"
        ;;
    "--build-image")
        BUILD_IMAGE="--build"
        ;;
    "--down")
        docker compose down
        exit 0
        ;;
    "--stop")
        docker compose stop
        exit 0
        ;;
    "--build"|"--clean")
        # Sent to every area by the root run.sh; there is no workspace here
        exit 0
        ;;
    esac
done

#_________________________RUN_________________________

if [ "$ENV_TYPE" != "l4t" ]; then
    echo "RealSense container currently supports l4t only. Use: ./run.sh realsense l4t"
    exit 1
fi

echo "Starting RealSense camera container (env: ${ENV_TYPE})..."
docker compose up $DETACHED $BUILD_IMAGE
