#!/bin/bash
# Usage: startLaunches.sh <instance_id>
# Starts the pipeline launch (acrobatic_peripheral.py), waits until its nodes are up, then starts the trainer launch
# (acrobatic_training.py), inside an instance that is already running. Output goes to log files. The launch PIDs
# go to the instance's PID file, so stopSimulation.sh stops them.

SCRIPT_FOLDER="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"

if [[ $# -ne 1 ]]; then
  echo "Usage: startLaunches.sh <instance_id>"
  exit 1
fi
export SIM_INSTANCE_ID="$1"
source "$SCRIPT_FOLDER/global.sh" || exit 1
export SETUP_ROS2="$SCRIPT_FOLDER/setupROS2Terminal.sh"

REQUIRED_NODES=(finalize_control fuse_perception contact_parser gz_ground_truth px4_emulator)
PIPELINE_TIMEOUT_SECONDS=60
PIPELINE_LAUNCH_FILE="acrobatic_peripheral.py"
TRAINER_LAUNCH_FILE="acrobatic_training.py"
PIPELINE_LAUNCH_LOG="$SIM_LAUNCH_LOG"
TRAINER_LAUNCH_LOG="/tmp/acrobatic_trainer_launch${INSTANCE_SUFFIX}.log"

# launch_in_background <launch file> <log file> [extra arguments]
launch_in_background() {
  local launch_file="$1"
  local log_path="$2"
  local extra_arguments="${3:-}"
  LAUNCH_FILE="$launch_file" LAUNCH_ARGUMENTS="$extra_arguments" setsid zsh -c '
    echo $$ >> "$SIM_PID_FILE"
    source "$SETUP_ROS2"
    exec ros2 launch launch_utils "$LAUNCH_FILE" ${=LAUNCH_ARGUMENTS}
  ' > "$log_path" 2>&1 < /dev/null &
}

visible_required_node_count() {
  local running_nodes
  local required_node
  local count=0
  running_nodes=$(zsh -c 'source "$SETUP_ROS2"; ros2 node list --no-daemon' 2>/dev/null)
  for required_node in "${REQUIRED_NODES[@]}"; do
    grep -qx "/$required_node" <<< "$running_nodes" && count=$((count + 1))
  done
  echo "$count"
}

#_ MAIN
if ! instance_is_running "$SIM_INSTANCE_ID"; then
  echo "[LAUNCHES $SIM_INSTANCE_ID] Instance $SIM_INSTANCE_ID is not running, start it first"
  exit 1
fi
if instance_has -f "ros2 launch launch_utils $PIPELINE_LAUNCH_FILE"; then
  echo "[LAUNCHES $SIM_INSTANCE_ID] The pipeline launch is already running"
  exit 1
fi

pin_current_process "$(cpu_list_for_instance "$SIM_INSTANCE_ID")"

echo "[LAUNCHES $SIM_INSTANCE_ID] Starting $PIPELINE_LAUNCH_FILE (log: $PIPELINE_LAUNCH_LOG)"
launch_in_background "$PIPELINE_LAUNCH_FILE" "$PIPELINE_LAUNCH_LOG"

pipeline_ready=false
for ((second = 0; second < PIPELINE_TIMEOUT_SECONDS; second++)); do
  if [[ "$(visible_required_node_count)" == "${#REQUIRED_NODES[@]}" ]]; then
    pipeline_ready=true
    break
  fi
  sleep 1
done
if [[ "$pipeline_ready" == false ]]; then
  echo "[LAUNCHES $SIM_INSTANCE_ID] Pipeline nodes did not all appear in ${PIPELINE_TIMEOUT_SECONDS}s, see $PIPELINE_LAUNCH_LOG"
  exit 1
fi

echo "[LAUNCHES $SIM_INSTANCE_ID] Starting $TRAINER_LAUNCH_FILE (log: $TRAINER_LAUNCH_LOG)"
launch_in_background "$TRAINER_LAUNCH_FILE" "$TRAINER_LAUNCH_LOG"