#!/bin/bash
source lib.sh

INPUT=$1

# Check type of environment (cpu, cuda, or l4t), default cpu
ENV_TYPE=cpu

if [ -f /etc/nv_tegra_release ]; then
  ENV_TYPE=l4t
elif command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi >/dev/null 2>&1; then
  ENV_TYPE=cuda
fi
echo "Detected environment: $ENV_TYPE"

# Reset .env
echo "" > docker/.env
add_or_update_variable docker/.env "USER_UID" "$(id -u)"
add_or_update_variable docker/.env "USER_GID" "$(id -g)"

# Check and build base image if it doesn't exist
check_image_exists "roborregos/home2:${ENV_TYPE}_base"
if [ $? -eq 1 ]; then
  docker compose -f docker/${ENV_TYPE}.yaml build
fi

# check arguments passed as --help or -h
if [ "$INPUT" == "--help" ] || [ "$INPUT" == "-h" ] || [ -z "$INPUT" ]; then
  cat << EOF
Usage: ./run.sh [area | task | command] [flags]

Description:
  This script is the main entry point to initialize and manage the Docker 
  container environment for the FRIDA robot. It automatically detects the 
  architecture (CPU, CUDA, L4T) and spins up the corresponding services.

Available Areas:
  vision             Spins up the containers for the vision area.
  manipulation       Spins up the containers for manipulation.
  navigation         Spins up the containers for navigation.
  hri                Spins up the containers for human-robot interaction.
  display            Spins up the standalone PyQt display UI.
  simulation         Spins up the Gazebo simulation (pick and place, or navigation).
  integration        Spins up the complete integration environment.
  zed                Starts the ZED camera in a container (with CycloneDDS SHM).
  realsense          Starts the fixed RealSense D435 camera in a container.
  frida_interfaces   Builds and configures FRIDA's custom interfaces/messages.

Competition Tasks:
  --hric             Runs the Human-Robot Interaction challenge.
  --ppc              Runs the Pick and Place challenge.
  --gpsr             Runs the General Purpose Service Robot challenge.
  --dlc              Runs the Doing Laundry Challenge.
  --restaurant       Runs the Restaurant challenge.
  --finals           Runs the finals stage routine.
  --safety           Runs the safety routine (nav + manipulation/hric + hri/ppc +
                     zed + ppc display + safety task manager; vision is not started).

Control Commands:
  --stop             Stops the running containers without removing them.
  --down             Stops and removes all containers, networks, and volumes.

Additional Flags:
  --build            Builds the ros2 packages inside the container.
  --build-image      Builds the Docker image for the specified area or task.
  --recreate         Forces the recreation of containers (useful for network or .env changes).
  --clean            Deletes the build/, log/, and install/ folders and frida_interfaces_cache/.

manipulation Flags:
  --il [--xbox]      Records imitation-learning demos: ZED + arm driver + recorder and its
                     web panel on port 8090 (no pick pipeline).
                     --xbox: with the Xbox controller and the RealSense.

frida_interfaces Module Flags (optional, default is all modules):
  --hri              Build hri (+ its dependencies).
  --vision           Build vision (+ its dependencies).
  --manipulation     Build manipulation; currently same as --all.
  --navigation       Build navigation (+ its dependencies).
  --task-manager     Build task_manager; currently same as --all.
  --all              Build everything (default).
  Dependencies of the requested modules are added automatically. The
  install only grows across builds; run --clean-interfaces to reset it.

Examples:
  ./run.sh hri --receptionist
  ./run.sh simulation --nav
  ./run.sh vision --build
  ./run.sh manipulation --il
  ./run.sh --gpsr --recreate
  ./run.sh --down
  ./run.sh frida_interfaces --vision --hri
EOF
  exit 0
fi

case $INPUT in
  frida_interfaces)
    shift
    run_frida_interfaces "$@"
    ;;
  --stop|--down|--clean|--build)
    control "$INPUT"
    ;;
  --clean-interfaces)
    clean_directories docker/frida_interfaces_cache
    ;;
  --hric|--ppc|--gpsr|--dlc|--restaurant|--finals|--safety)
    run_task "$@"
    ;;
  vision|manipulation|navigation|integration|hri|zed|realsense|display|roudi|simulation)
    # The demo recorder needs the ZED, and with the controller the RealSense too
    if [ "$1 $2" == "manipulation --il" ] && [[ ! "$*" =~ --(stop|down) ]]; then
      INPUT=zed
      run_area zed -d || exit 1
      if [[ " $* " == *" --xbox "* ]]; then
        INPUT=realsense
        run_area realsense -d || exit 1
      fi
      INPUT=manipulation
    fi
    run_area "$@"
    ;;
  --update-map)
    update_map "$@"
    ;;
  *)
    ./run.sh --help
    exit 1
    ;;
esac
