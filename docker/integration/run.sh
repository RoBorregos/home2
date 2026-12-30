#!/bin/bash
source ../../lib.sh

#_________________________ARGUMENTS_________________________

ARGS=("$@")  # Save all arguments in an array
TASK=${ARGS[0]}
ENV_TYPE="${*: -1}"

parse_common_flags "" "${ARGS[@]}"

BAG=""
BAG_DEPTH=""
for arg in "${ARGS[@]}"; do
  case $arg in
    "--bag")       BAG="true" ;;
    "--bag-depth") BAG="true"; BAG_DEPTH="--depth" ;;
  esac
done

#_________________________SETUP_________________________

setup_common_env "integration" ""

case $ENV_TYPE in
  "cuda")
      add_or_update_variable .env "DOCKER_RUNTIME" "nvidia"
      ;;
  "l4t")
      add_or_update_variable .env "DOCKER_RUNTIME" "nvidia"
      add_or_update_variable .env "DISPLAY" ":0"
      ;;
esac

#_________________________RUN_________________________

# Commands to run inside the container
# The baml_client dirs are untracked codegen output from baml_src. Clear them
# before generating: baml-cli refuses to overwrite files whose content changed
# since it wrote them ("output directory contains files that BAML did not
# generate"), which otherwise blocks container startup. Never hand-edit
# baml_client — edit baml_src and regenerate.
CLEAN_BAML_CLIENT="rm -rf /workspace/src/task_manager/task_manager/utils/baml_client /workspace/src/hri/packages/nlp/nlp/assets/baml_client"
GENERATE_BAML_CLIENT="$CLEAN_BAML_CLIENT && baml-cli generate --from /workspace/src/task_manager/task_manager/utils/baml_src/"
SOURCE_ROS="source /opt/ros/jazzy/setup.bash"
SOURCE_INTERFACES="if [ -f frida_interfaces_cache/install/local_setup.bash ]; then source frida_interfaces_cache/install/local_setup.bash; fi"
SOURCE="if [ -f install/setup.bash ]; then source install/setup.bash; fi"
COLCON="colcon build --symlink-install --packages-ignore frida_interfaces frida_constants xarm_msgs --packages-up-to task_manager"
CYCLONE_SOURCE="source /usr/local/bin/cyclonedds_setup.sh"

if [ "$BUILD" == "true" ]; then
    SETUP="$GENERATE_BAML_CLIENT && $SOURCE_ROS && $CYCLONE_SOURCE &&$SOURCE_INTERFACES && $COLCON && $SOURCE"
else
    SETUP="$SOURCE_ROS && $SOURCE_INTERFACES && $CYCLONE_SOURCE && $SOURCE"
fi

INTERACTIVE=""
case $TASK in
    "--hric")
        RUN="ros2 run task_manager hric_task_manager.py"
        ;;
    "--help-me-carry")
        RUN="ros2 run task_manager help_me_carry.py"
        ;;
    "--gpsr")
        RUN="ros2 run task_manager gpsr_task_manager.py"
        ;;
    "--restaurant")
        RUN="ros2 run task_manager restaurant_task_manager.py"
        ;;
    "--test-hri")
        RUN="ros2 run task_manager test_hri_manager.py"
        ;;
    "--ppc")
        RUN="ros2 run task_manager pickandplace_task_manager.py"
        ;;
    "--dlc")
        RUN="ros2 run task_manager doing_laundry_task_manager.py"
        ;;
    "--finals")
        RUN="ros2 run task_manager finals_task_manager.py"
        ;;
    "--safety")
        RUN="ros2 run task_manager safety_task_manager.py"
        ;;
    "--demo-becas")
        RUN="ros2 run task_manager demo_becas.py"
        ;;
    "--demo-roborregosday")
        RUN="ros2 run task_manager demo_roborregosday.py"
        # Reads operator commands from the terminal, so it needs an attached stdin
        INTERACTIVE="true"
        ;;
    *)
        RUN="bash"
        ;;
esac

# exec: the recorder must get Docker's stop signal itself to close the bag
if [ -n "$BAG" ] && [ "$RUN" != "bash" ]; then
    GIT_COMMIT=$(git describe --always --dirty --exclude '*' 2>/dev/null || echo unknown)
    GIT_BRANCH=$(git rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)
    RUN="exec python3 /workspace/src/task_manager/scripts/util_nodes/record_run.py --task ${TASK#--} $BAG_DEPTH --commit $GIT_COMMIT --branch $GIT_BRANCH -- $RUN"
fi

# Propagate TEST_NLP / NLP_* into the container for --test-hri benchmark mode.
NLP_EXPORTS=""
if [ -n "${TEST_NLP:-}" ]; then
    NLP_EXPORTS="export TEST_NLP=$(printf '%q' "$TEST_NLP")"
    for v in NLP_MODEL_ALIAS NLP_MODEL_NAME NLP_MODEL_FILE NLP_OLLAMA_URL NLP_TASKS NLP_RUNS NLP_RESULTS_DIR NLP_BACKEND; do
        val="${!v:-}"
        NLP_EXPORTS="$NLP_EXPORTS && export $v=$(printf '%q' "$val")"
    done
fi

if [ -n "$NLP_EXPORTS" ]; then
    COMMAND="$NLP_EXPORTS && $SETUP && $RUN"
else
    COMMAND="$SETUP && $RUN"
fi

if [ "$UPLOAD_IMAGE" == "true" ]; then
  echo "Uploading integration image to DockerHub (env: ${ENV_TYPE})..."
  ensure_and_upload_image "roborregos/home2:integration-${ENV_TYPE}" "docker-compose.yml"
fi

if { [ "$RUN" = "bash" ] || [ -n "$INTERACTIVE" ]; } && [ -z "$DETACHED" ]; then
    ALREADY_RUNNING=$(docker ps -q -f name="integration")
    if [ -z "$ALREADY_RUNNING" ] || [ -n "$BUILD_IMAGE" ]; then
        docker compose up -d $BUILD_IMAGE
    fi
    docker compose exec integration bash -c "$COMMAND"
else
    add_or_update_variable .env "COMMAND" "$COMMAND"
    docker compose up $DETACHED $BUILD_IMAGE
fi
