#!/bin/bash
# Restart ONLY the Gazebo server (headless). The ros_gz_bridge and the pipeline keep running.
# Exit code 0 when the new server publishes /clock, 1 otherwise.

SCRIPT_FOLDER="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_FOLDER/startSimulation.sh"   # defines start_gazebo, main is not run when sourced

SERVER_PATTERN="$GAZEBO_SERVER_PATTERN"
STOP_TIMEOUT_SECONDS=10
OLD_CLOCK_TIMEOUT_SECONDS=15
NEW_CLOCK_TIMEOUT_SECONDS=60

#: Do not reset if stop has been called
if ! instance_is_running "$SIM_INSTANCE_ID"; then
  exit 1
fi

#: Stop the old server: SIGINT first, SIGKILL if it hangs
instance_signal -INT -f "$SERVER_PATTERN"
for ((second = 0; second < STOP_TIMEOUT_SECONDS; second++)); do
  instance_has -f "$SERVER_PATTERN" || break
  sleep 1
done
if instance_has -f "$SERVER_PATTERN"; then
  echo "[RESTART GZ] Server did not stop, killing it"
  instance_signal -KILL -f "$SERVER_PATTERN"
  sleep 1
fi

#: Wait until the old /clock is gone, so we do not mistake it for the new server
for ((second = 0; second < OLD_CLOCK_TIMEOUT_SECONDS; second++)); do
  gz topic -l 2>/dev/null | grep -q "/clock" || break
  sleep 1
done

#: Start the new server and wait for its /clock
start_gazebo
for ((second = 0; second < NEW_CLOCK_TIMEOUT_SECONDS; second++)); do
  if gz topic -l 2>/dev/null | grep -q "/clock"; then
    instance_pids -f "$SERVER_PATTERN" >> "$SIM_PID_FILE"
    echo "[RESTART GZ] Gazebo is back"
    exit 0
  fi
  sleep 1
done

echo "[RESTART GZ] Gazebo did not publish /clock in time"
exit 1