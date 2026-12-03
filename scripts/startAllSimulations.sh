#!/bin/bash
# Usage: startAllSimulations.sh [instance_count]
# Starts the parallel instances 1..N. Instance 0 (the normal single run) is left alone, so both can coexist.
# Optional: GUI_INSTANCE=1 startAllSimulations.sh 4   (Gazebo GUI for that instance only)

SCRIPT_FOLDER="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
source "$SCRIPT_FOLDER/global.sh" || exit 1

INSTANCE_COUNT="${1:-4}"
CLOCK_TIMEOUT_SECONDS=90

wait_for_gazebo_clock() {
  (
    select_instance "$1" || exit 1
    for ((second = 0; second < CLOCK_TIMEOUT_SECONDS; second++)); do
      gz topic -l 2>/dev/null | grep -q "/clock" && exit 0
      sleep 1
    done
    exit 1
  )
}

for ((instance_id = 1; instance_id <= INSTANCE_COUNT; instance_id++)); do
  if instance_is_running "$instance_id"; then
    echo "[START ALL] Instance $instance_id is already running, skipping"
    continue
  fi

  echo "[START ALL] Starting instance $instance_id of $INSTANCE_COUNT"
  start_gui=0
  [[ "$instance_id" == "${GUI_INSTANCE:-}" ]] && start_gui=1

  SIM_INSTANCE_ID="$instance_id" START_GUI="$start_gui" bash "$SCRIPT_FOLDER/startSimulation.sh"

  # Start the next one only when this Gazebo is up, so the instances don't fight for CPU while booting
  if ! wait_for_gazebo_clock "$instance_id"; then
    echo "[START ALL] Instance $instance_id did not publish /clock in ${CLOCK_TIMEOUT_SECONDS}s"
  fi
done
echo "[START ALL] Done"