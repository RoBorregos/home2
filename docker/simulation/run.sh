#!/bin/bash
# Gazebo simulation area: pick and place (manip) or navigation (nav).
source ../../lib.sh
set -e

#_________________________ARGUMENTS_________________________

ARGS=("$@")
TASK=${ARGS[0]}
ENV_TYPE="${*: -1}"

if [[ ! "$ENV_TYPE" =~ ^(cpu|cuda|l4t)$ ]]; then
  ENV_TYPE="cpu"
fi

COMPOSE_FILE="docker-compose.yaml"
parse_common_flags "$COMPOSE_FILE" "${ARGS[@]}"

# The Gazebo window and RViz open by default
AREA=manip
GUI=true
RVIZ_VIEW=true
MOVEIT_RVIZ=false
SIM_TIME_ONLY=false
for arg in "${ARGS[@]}"; do
  case $arg in
    --manip) AREA=manip ;;
    --nav) AREA=nav ;;
    --all) AREA=all ;;
    --door) AREA=door ;;
    --door-nav) AREA=door_nav ;;
    --door-suite) AREA=door; RVIZ_VIEW=false ;;
    --headless) GUI=false ;;
    --no-rviz) RVIZ_VIEW=false ;;
    --moveit-rviz) MOVEIT_RVIZ=true ;;
    --rl) SIM_TIME_ONLY=true ;;
  esac
done

usage() {
  cat <<USAGE
Usage: ./run.sh simulation [task] [flags]

Tasks:
  (none)           Open a shell in the sim container (ROS already sourced)
  --manip          Start the pick-and-place sim (pnp_table world, static base)
  --nav            Start the navigation sim (arena from the robocup2026_1 map)
  --all            Start both stacks in the arena world (no objects to pick there)
  --door           Start the manipulation stack on the mobile base in front of a pull door
  --door-nav       The door world with the manipulation and navigation stacks (door_house map)
  --door-tm        Drive to the door, open it and drive through (needs --door-nav)
  --door-suite     Open every door width and hinge side with random odometry drift, the sim
                   restarted per run (env DOOR_WIDTHS, DOOR_SIDES, DOOR_RUNS); --door takes
                   DOOR_WIDTH and DOOR_HINGE; both take DOOR_SWING (arc: the arm pulls from
                   beside the door). Summary in docker/simulation/logs/door_suite.txt
  --task <name>    Run a real task manager on a seeded rulebook scenario and score it
                   (ppc; flags: --seed N, --gui). Report in docker/simulation/logs/runs/
  --scenario <f>   Replay a saved scenario.json
  --suite          Run several seeds and summarize (flags: --tasks ppc --seeds 1,2,3)
  --episodes       Run episodes on the running sim, reset between them instead of relaunched
                   (flags: -n 20 --params tune.json [-- <episode command>]; default the --tm task)
  --test           Run the harness unit tests
  --tm             Run the pick-and-place task manager (foreground)
  --nav-tm         Run the navigation task manager (foreground)
  --rviz           Open RViz on the running sim
  --status         Show the running sim processes and their memory
  --kill           Kill the sim processes, keep the container

Flags:
  --build          Fetch the object meshes and build the ROS workspace
  --build-image    Rebuild the Docker image first
  --headless       Do not open the Gazebo window
  --no-rviz        Do not open RViz
  --moveit-rviz    Also open MoveIt's own RViz
  --rl             Time every sim node and the pick pipeline on sim time only (needed by --episodes)
  --recreate       Recreate the container
  --stop | --down  Stop / remove the container
  --clean          Delete build/, install/ and log/

Examples:
  ./run.sh simulation --build --build-image
  ./run.sh simulation --nav
  ./run.sh simulation --nav-tm
  ./run.sh simulation --manip --headless --no-rviz
  ./run.sh simulation --task ppc --seed 3
  DOOR_WIDTH=0.9 DOOR_HINGE=left ./run.sh simulation --door
  DOOR_SWING=arc DOOR_RUNS=1 DOOR_WIDTHS=0.80 DOOR_SIDES=right ./run.sh simulation --door-suite --headless
  ./run.sh simulation --door-suite --headless
  SIM_RTF=2 ./run.sh simulation --manip --rl --headless --no-rviz && ./run.sh simulation --episodes -n 20
  SIM_INSTANCE=1 ./run.sh simulation --manip --rl --headless --no-rviz   # a second sim beside the first

Env: SIM_RTF (physics real-time factor, 0 = as fast as the CPU allows), SIM_INSTANCE (N > 0 runs
its own sim in the container: DDS domain +N, gz partition, logs in docker/simulation/logs/instanceN)
USAGE
}

case $TASK in
  -h|--help|help) usage; exit 0 ;;
esac

# The environment type and run.sh's own flags stay here; the rest goes to the task harness
HARNESS_ARGS=()
for arg in "${ARGS[@]}"; do
  [[ "$arg" =~ ^(cpu|cuda|l4t|-d|--build|--build-image|--upload-image|--clean|--recreate|--headless|--no-rviz|--moveit-rviz|--rl)$ ]] \
    || HARNESS_ARGS+=("$arg")
done

#_________________________SETUP_________________________

setup_common_env "simulation"
# Built on plain ros:jazzy, not the FRIDA base image: Gazebo Harmonic, gz_ros2_control
# and nav2 come from the ROS 2 Jazzy archive and nothing else in the image is shared.
add_or_update_variable .env "BASE_IMAGE" "ros:jazzy"
add_or_update_variable .env "IMAGE_NAME" "roborregos/home2:simulation-${ENV_TYPE}"
if [ "$ENV_TYPE" != "cpu" ]; then
  add_or_update_variable .env "DOCKER_RUNTIME" "nvidia"
  # Hybrid-GPU laptops otherwise render the Gazebo window through Mesa and it freezes
  add_or_update_variable .env "GLX_VENDOR" "nvidia"
  add_or_update_variable .env "NV_PRIME" "1"
fi
mkdir -p build install log cache/gz cache/ultralytics logs

COMPOSE="docker compose -f $COMPOSE_FILE"
SETUP="source /opt/ros/jazzy/setup.bash && source /usr/local/bin/cyclonedds_setup.sh && if [ -f install/setup.bash ]; then source install/setup.bash; fi"
PACKAGES="frida_interfaces frida_constants frida_gz_sim frida_task_sim task_manager manipulation_general xarm6_ikfast_plugin nav_main map_context ira_laser_tools"
IGNORE="realsense_gazebo_plugin xarm_gazebo mujoco_ros2_control mujoco_spawn vamp vamp_moveit_plugin omnidriver sllidar_ros2 p9n_node p9n_interface"

# Parallel sims share the container; instance N gets its own DDS domain, gz partition and logs
SIM_INSTANCE=${SIM_INSTANCE:-0}
LOGS=logs
INSTANCE_ENV=""
if [ "$SIM_INSTANCE" != 0 ]; then
  LOGS=logs/instance$SIM_INSTANCE
  INSTANCE_ENV="-e GZ_PARTITION=frida_sim_$SIM_INSTANCE"
  mkdir -p "$LOGS"
fi
# This instance's PIDs matching a pattern: its processes carry its ROS_DOMAIN_ID
MINE='mine() { for p in $(pgrep -f "$1"); do grep -qz "^ROS_DOMAIN_ID=$DOMAIN\$" /proc/$p/environ 2>/dev/null && echo $p; done; }'

ensure_container() {
  if [ -n "$BUILD_IMAGE" ] || [ -z "$(docker ps -q -f name=^home2-simulation$)" ]; then
    $COMPOSE up -d $BUILD_IMAGE
  fi
}

in_container() {
  local tty_flag="-i"
  [ -t 0 ] && tty_flag="-it"
  docker exec $tty_flag -e ROS_DOMAIN_ID=$DOMAIN $INSTANCE_ENV home2-simulation bash -c "$SETUP && $1"
}

in_background() {
  local name=$1
  local cmd=$2
  docker exec -d -e ROS_DOMAIN_ID=$DOMAIN $INSTANCE_ENV home2-simulation bash -c "$SETUP && exec $cmd > /workspace/sim_$LOGS/$name.log 2>&1"
  echo "started $name (log: docker/simulation/$LOGS/$name.log)"
}

build_ws() {
  # Capped parallelism: PCL/MoveIt translation units need ~2 GB each
  # baml_client is untracked codegen; baml-cli refuses to overwrite stale output
  local baml="rm -rf /workspace/src/task_manager/task_manager/utils/baml_client /workspace/src/hri/packages/nlp/nlp/assets/baml_client && baml-cli generate --from /workspace/src/task_manager/task_manager/utils/baml_src/"
  in_container "$baml && bash /workspace/src/simulation/frida_gz_sim/scripts/fetch_models.sh && MAKEFLAGS=-j${BUILD_JOBS:-4} colcon build --symlink-install --parallel-workers ${BUILD_WORKERS:-2} --packages-up-to $PACKAGES --packages-ignore $IGNORE --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"
}

# Blocks until every pattern appears in its log, or fails after a timeout
wait_for_logs() {
  local deadline=$((SECONDS + ${READY_TIMEOUT:-300}))
  local pair
  for pair in "$@"; do
    until grep -q "${pair#*:}" "$LOGS/${pair%%:*}.log" 2>/dev/null; do
      if [ $SECONDS -ge $deadline ]; then
        echo "timed out waiting for '${pair#*:}' in docker/simulation/$LOGS/${pair%%:*}.log" >&2
        return 1
      fi
      sleep 2
    done
  done
}

# Per-area world and spawn: nav drives the base around the arena built from the map
sim_args() {
  case $AREA in
    manip) echo "gui:=$GUI" ;;
    nav)
      # Nothing consumes the ZED stream here, so render it slowly and leave the CPU to physics
      echo "gui:=$GUI world:=arena_robocup2026_1.sdf mobile_base:=true grasp_assist:=false" \
           "camera_rate:=2 spawn_x:=4.1776 spawn_y:=-11.6974 spawn_z:=0.02 spawn_yaw:=-1.9890" ;;
    door|door_nav)
      # Facing the door, the lever ahead of the arm
      echo "gui:=$GUI world:=door_house.sdf mobile_base:=true grasp_assist:=false door:=true odom_drift:=true" \
           "door_width:=$DOOR_WIDTH door_hinge_side:=$DOOR_HINGE" \
           "spawn_x:=$DOOR_X spawn_y:=$DOOR_Y spawn_z:=0.02 spawn_yaw:=$DOOR_YAW" ;;
    all)
      # Both stacks on one machine: half the camera rate so nav2 keeps its control loop
      echo "gui:=$GUI world:=arena_robocup2026_1.sdf mobile_base:=true grasp_assist:=false" \
           "camera_rate:=5 spawn_x:=4.1776 spawn_y:=-11.6974 spawn_z:=0.02 spawn_yaw:=-1.9890" ;;
  esac
}

# The door leaf (m, frida_gz_sim/door.py) and its hinge side seen from the robot facing it
DOOR_WIDTH=${DOOR_WIDTH:-0.794}
DOOR_HINGE=${DOOR_HINGE:-right}
# The pipeline's door_swing_mode (door.SWING_MODES), its default when empty; "arc" stands beside the door
DOOR_SWING=${DOOR_SWING:-}

# The lever 8 cm outside the robot's middle, wherever the width and hinge side put it
# (arc: centred on the leaf, as nav leaves it; the pipeline finds the hinge side and lines up beside the door)
door_spawn_y() {
  [ "$DOOR_SWING" = arc ] && { echo 0.000; return; }
  awk -v w="$DOOR_WIDTH" -v s="$([ "$DOOR_HINGE" = right ] && echo 1 || echo -1)" 'BEGIN { printf "%.3f", s * (0.147 - w / 2) }'
}

# The door_house map is built from this spawn pose (mapper_params_door.yaml)
DOOR_X=${DOOR_SPAWN_X:-$([ "$DOOR_SWING" = arc ] && echo 0.73 || echo 0.75)}
DOOR_Y=${DOOR_SPAWN_Y:-$(door_spawn_y)}
DOOR_YAW=${DOOR_SPAWN_YAW:-3.1416}

start_all() {
  kill_sim
  # The windows inside the container need access to the host X server
  if [ "$GUI" = true ] || [ "$RVIZ_VIEW" = true ] || [ "$MOVEIT_RVIZ" = true ]; then
    xhost +local: >/dev/null
  fi
  rm -f $LOGS/sim.log $LOGS/manipulation.log $LOGS/vision.log $LOGS/rviz.log $LOGS/navigation.log
  in_background sim "ros2 launch frida_gz_sim sim.launch.py $(sim_args) rtf:=${SIM_RTF:-1.0} sim_time_only:=$SIM_TIME_ONLY"
  wait_for_logs "sim:activated xarm6_traj_controller"

  if [ "$AREA" = manip ] || [ "$AREA" = all ] || [ "$AREA" = door ] || [ "$AREA" = door_nav ]; then
    in_background manipulation "ros2 launch frida_gz_sim sim_manipulation.launch.py show_rviz:=$MOVEIT_RVIZ sim_time_only:=$SIM_TIME_ONLY"
    in_background vision "ros2 launch frida_gz_sim sim_vision.launch.py"
  fi
  if [ "$AREA" = nav ] || [ "$AREA" = all ]; then
    in_background navigation "ros2 launch frida_gz_sim sim_nav.launch.py"
  fi
  if [ "$AREA" = door_nav ]; then
    in_background navigation "ros2 launch frida_gz_sim sim_nav.launch.py map_name:=door_house spawn_x:=$DOOR_X spawn_y:=$DOOR_Y spawn_yaw:=$DOOR_YAW mapper_params_file:=/workspace/install/frida_gz_sim/share/frida_gz_sim/config/mapper_params_door.yaml"
  fi

  echo "waiting for the stack to come up..."
  # slam_toolbox loading the pose graph and nav2 activating take longer than manipulation
  [ "$AREA" = manip ] || [ "$AREA" = door ] || READY_TIMEOUT=${READY_TIMEOUT:-420}
  case $AREA in
    manip) wait_for_logs "sim:Grasp attach ready" "manipulation:Manipulation core started" "vision:Loaded models" ;;
    door) wait_for_logs "sim:Door sim ready" "manipulation:Manipulation core started" "vision:Loaded models" ;;
    door_nav) wait_for_logs "sim:Door sim ready" "manipulation:Manipulation core started" "vision:Loaded models" "navigation:Finished Setup, Starting monitoring" ;;
    nav) wait_for_logs "navigation:Finished Setup, Starting monitoring" ;;
    all) wait_for_logs "manipulation:Manipulation core started" "vision:Loaded models" "navigation:Finished Setup, Starting monitoring" ;;
  esac
  # The pipeline's hinge side matches the generated door (arc: auto, from where it sees the handle)
  if [ "$AREA" = door ] || [ "$AREA" = door_nav ]; then
    in_container "ros2 param set /manipulation_core door_hinge_side $([ "$DOOR_SWING" = arc ] && echo auto || echo "$DOOR_HINGE")"
    [ -z "$DOOR_SWING" ] || in_container "ros2 param set /manipulation_core door_swing_mode $DOOR_SWING"
  fi
  # RViz needs the planning scene, so it starts once move_group is up
  if [ "$RVIZ_VIEW" = true ]; then
    start_rviz
  fi
  echo "simulation ready"
}

start_rviz() {
  xhost +local: >/dev/null
  local config=sim.rviz
  [ "$AREA" = nav ] && config=sim_nav.rviz
  in_background rviz "ros2 launch frida_gz_sim sim_rviz.launch.py config:=$config"
}

door_suite() {
  local summary=logs/door_suite.txt drift result run
  : > "$summary"
  for DOOR_WIDTH in ${DOOR_WIDTHS:-0.75 0.80 0.85 0.90}; do
    for DOOR_HINGE in ${DOOR_SIDES:-left right}; do
      for run in $(seq "${DOOR_RUNS:-1}"); do
        DOOR_Y=${DOOR_SPAWN_Y:-$(door_spawn_y)}
        # Odometry scale, yaw per metre and yaw per radian turned, drawn as the DoorWorld tests draw them
        drift=$(awk -v seed="$RANDOM" 'BEGIN { srand(seed); printf "%.3f %.3f %.3f", 0.06 * rand() - 0.03, 0.04 * rand() - 0.02, 0.06 * rand() - 0.03 }')
        read -r scale per_m per_rad <<< "$drift"
        # A stack that times out still gets its run, which then fails, so the suite goes on
        start_all || true
        in_container "ros2 param set /odom_drift scale $scale && ros2 param set /odom_drift yaw_per_m $per_m && ros2 param set /odom_drift yaw_per_rad $per_rad" >/dev/null || true
        result=$(in_container "ros2 run frida_gz_sim sim_door_task_manager.py --ros-args -p nav:=false -p use_sim_time:=true" 2>&1 | tr -d '\r' | grep -o 'RESULT.*' | tail -1)
        echo "width $DOOR_WIDTH hinge $DOOR_HINGE drift $drift: ${result:-RESULT failure (no report)}" | tee -a "$summary"
      done
    done
  done
  kill_sim
  echo "$(grep -c 'RESULT success' "$summary")/$(wc -l < "$summary") runs passed (docker/simulation/$summary)"
}

kill_sim() {
  # Bracketed patterns keep pgrep from matching (and killing) this very shell
  docker exec -e DOMAIN=$DOMAIN home2-simulation bash -c "$MINE; kill -INT \$(mine '[r]os2 launch') 2>/dev/null; sleep 3; kill -9 \$(mine '[g]z sim') \$(mine '[/]workspace/install/') \$(mine '[/]opt/ros/jazzy/lib/') 2>/dev/null; true" >/dev/null 2>&1 || true
  # Starting a new stack while the old one still holds its DDS endpoints leaves the
  # /clock bridge dead, so wait for the processes to actually go
  local waited=0
  while docker exec -e DOMAIN=$DOMAIN home2-simulation bash -c "$MINE; [ -n \"\$(mine '[g]z sim|[/]opt/ros/jazzy/lib/ros_gz_bridge')\" ]" 2>/dev/null; do
    [ $waited -ge 20 ] && break
    sleep 1
    waited=$((waited + 1))
  done
}

#_________________________RUN_________________________

if [ "$UPLOAD_IMAGE" == "true" ]; then
  echo "Uploading simulation image to DockerHub (env: ${ENV_TYPE})..."
  ensure_and_upload_image "roborregos/home2:simulation-${ENV_TYPE}" "$COMPOSE_FILE"
fi

ensure_container
DOMAIN=$(( $(docker exec home2-simulation printenv ROS_DOMAIN_ID 2>/dev/null || echo 77) + SIM_INSTANCE ))
if [ "$BUILD" == "true" ]; then
  build_ws
fi
# RL tools, also in Dockerfile.simulation: installed here while the l4t image can't be rebuilt (torch pin)
if [ "$SIM_TIME_ONLY" = true ]; then
  in_container "python3 -c 'import optuna' 2>/dev/null || pip3 install -q optuna==5.1.0" \
    || echo "could not install optuna (offline?): --tune needs it" >&2
fi
# The door's physics (door_physics.py), also in Dockerfile.simulation
if [ "$AREA" = door ] || [ "$AREA" = door_nav ]; then
  in_container "python3 -c 'import mujoco' 2>/dev/null || pip3 install -q mujoco==3.3.7" \
    || echo "could not install mujoco (offline?): door_sim needs it" >&2
fi

case $TASK in
  --manip|--nav|--all|--door|--door-nav) start_all ;;
  --door-tm) in_container "ros2 run frida_gz_sim sim_door_task_manager.py --ros-args -p use_sim_time:=true" ;;
  --door-suite) door_suite ;;
  --task|--scenario)
    kill_sim
    in_container "ros2 run frida_task_sim run_scenario.py ${HARNESS_ARGS[*]}" ;;
  --suite)
    kill_sim
    in_container "ros2 run frida_task_sim run_suite.py ${HARNESS_ARGS[*]:1}" ;;
  --episodes) in_container "ros2 run frida_gz_sim episodes.py ${HARNESS_ARGS[*]:1}" ;;
  --test) in_container "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q /workspace/src/simulation/frida_task_sim/test /workspace/src/simulation/frida_gz_sim/test" ;;
  --tm) in_container "ros2 run frida_gz_sim sim_pnp_task_manager.py" ;;
  --nav-tm) in_container "ros2 run frida_gz_sim sim_nav_task_manager.py" ;;
  --rviz) start_rviz ;;
  --status) docker exec home2-simulation bash -c "ps -eo pid,etime,rss,args --sort=-rss | grep -E 'gz sim|move_group|ros2|python3' | grep -v grep | cut -c1-160" ;;
  --kill) kill_sim ;;
  # --build and the other common flags have already run; a bare call opens a shell
  --build|--build-image|--clean|--recreate|-d|cpu|cuda|l4t|"")
    if [ "$BUILD" != "true" ]; then in_container "bash"; fi ;;
  *) usage; exit 1 ;;
esac
