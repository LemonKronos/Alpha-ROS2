#!/bin/bash
# Usage: openTerminal.sh [instance_id]     (default 0)
# Opens a ROS2 terminal inside a running instance. It is closed when the instance is stopped.

SCRIPT_FOLDER="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
export SIM_INSTANCE_ID="${1:-0}"
source "$SCRIPT_FOLDER/global.sh" || exit 1
export SETUP_ROS2="$SCRIPT_FOLDER/setupROS2Terminal.sh"

if ! instance_is_running "$SIM_INSTANCE_ID"; then
  echo "[TERMINAL] Instance $SIM_INSTANCE_ID is not running"
  exit 1
fi

pin_current_process "$(cpu_list_for_instance "$SIM_INSTANCE_ID")"

kitty --title "ROS2${INSTANCE_SUFFIX}" zsh -c '
  source "$SETUP_ROS2"
  exec zsh
' > /dev/null 2>&1 &
echo $! >> "$SIM_PID_FILE"
echo "[TERMINAL] Opened a terminal for instance $SIM_INSTANCE_ID"