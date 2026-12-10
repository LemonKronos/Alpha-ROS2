#!/bin/bash
# Usage: stopSimulation.sh [instance_id ...]
# No argument: stop EVERY instance that was started by the scripts and is still running.

SCRIPT_FOLDER="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
source "$SCRIPT_FOLDER/global.sh" || exit 1

stop_one_instance() {
  local instance_id="$1"
  local process_id
  local killed_count=0
  select_instance "$instance_id" || return 1

  echo "[STOP SIM] Stopping instance $instance_id (partition $GZ_PARTITION, ROS domain $ROS_DOMAIN_ID)..."

  #_ 0. ROS launches (SIGINT, like Ctrl-C), then whatever nodes they left behind
  instance_signal -INT -f "$LAUNCH_FILE_PATTERN"
  for ((second = 0; second < 5; second++)); do
    instance_has -f "$LAUNCH_FILE_PATTERN" || break
    sleep 1
  done
  instance_signal -KILL -f "$LAUNCH_FILE_PATTERN"

  instance_signal -INT -f "$NODE_PROCESS_PATTERN"
  for ((second = 0; second < 5; second++)); do
    instance_has -f "$NODE_PROCESS_PATTERN" || break
    sleep 1
  done
  instance_signal -KILL -f "$NODE_PROCESS_PATTERN"

  #_ 1. Kill PIDs stored in the PID file
  while read -r process_id; do
    # Safety: don't kill this script or its parent shell
    if [[ -n "$process_id" ]] && [[ "$process_id" != "$$" ]] && [[ "$process_id" != "$PPID" ]]; then
      if kill -0 "$process_id" 2>/dev/null; then
        kill "$process_id" 2>/dev/null
        killed_count=$((killed_count + 1))
      fi
    fi
  done < "$SIM_PID_FILE"
  rm -f "$SIM_PID_FILE"

  #_ 2. Explicit PX4 processes
  instance_signal -TERM -x px4
  instance_signal -TERM -x micrortps_agent
  instance_signal -TERM -x MicroXRCEAgent

  #_ 3. Gazebo processes
  instance_signal -INT -f "$GAZEBO_SERVER_PATTERN"
  instance_signal -KILL -f "$GAZEBO_CLIENT_PATTERN"
  for ((second = 0; second < 5; second++)); do
    instance_has -f "$GAZEBO_SERVER_PATTERN" || break
    sleep 1
  done
  instance_signal -KILL -f "$GAZEBO_SERVER_PATTERN"

  #_ 4. ros_gz_bridge parameter bridge, visualization tools, QGroundControl
  instance_signal -TERM -f "parameter_bridge"
  instance_signal -TERM -x rviz2
  instance_signal -KILL -x QGroundControl

  #_ 5. ROS 2 daemon of this domain
  instance_signal -TERM -f _ros2_daemon

  echo "[STOP SIM] Instance $instance_id stopped ($killed_count processes from its PID list)"
}

#_ Which instances?
requested_ids=("$@")
stop_everything=false
if [[ ${#requested_ids[@]} -eq 0 ]]; then
  stop_everything=true
  mapfile -t requested_ids < <(list_instance_ids)
fi

stopped_count=0
for instance_id in "${requested_ids[@]}"; do
  if instance_is_running "$instance_id"; then
    stop_one_instance "$instance_id"
    stopped_count=$((stopped_count + 1))
  else
    rm -f "$(sim_pid_file_for "$instance_id")"          # stale PID file: remove silently
    if [[ "$stop_everything" == false ]]; then
      echo "[STOP SIM] Instance $instance_id is not running"
    fi
  fi
done

if [[ "$stopped_count" -eq 0 ]]; then
  if [[ "$stop_everything" == true ]]; then
    echo "[STOP SIM] No simulation instance started by the scripts is running."
    notify-send -e -t 2000 "[STOP SIM]" "No simulation instance started by the scripts is running" -i /home/mr_lemon/Pictures/icons/alpha.png
  fi
  exit 0
fi

#_ Shared cleanup, once (never touches files a live node still uses)
sleep 1
for shared_memory_file in /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*; do
  [[ -e "$shared_memory_file" ]] && ! fuser -s "$shared_memory_file" 2>/dev/null && rm -f "$shared_memory_file"
done

#_ Web control emulator window (only when stopping everything)
if [[ "$stop_everything" == true ]]; then
  hyprctl clients -j | jq -r '.[] | select(.class == "brave-browser" and .title == "Alpha HTML Controller - Brave") | .address' | xargs -r -I {} hyprctl dispatch closewindow address:{}
fi

echo "[STOP SIM] Cleanup completed safely!"
notify-send -e -t 2000 "[STOP SIM]" "Cleanup completed safely" -i /home/mr_lemon/Pictures/icons/alpha.png