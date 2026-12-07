#!/bin/bash

#: Instance model
# Every instance has a whole-number id. A normal single run is instance 0.
# Parallel training uses 1..N, so instance 0 and the parallel instances can run at the same time.
sim_pid_file_for() {
    echo "/tmp/sim_pids_$1.txt"
}

# select_instance <id>: sets every per-instance variable. The only place the naming rule is defined.
select_instance() {
    local instance_id="$1"
    if [[ ! "$instance_id" =~ ^(0|[1-9][0-9]*)$ ]]; then
        echo "[global.sh] SIM_INSTANCE_ID must be a whole number without leading zeros, got '$instance_id'"
        return 1
    fi
    export SIM_INSTANCE_ID="$instance_id"
    export GZ_PARTITION="alpha_${instance_id}"
    export ROS_DOMAIN_ID=$((20 + instance_id))
    export XRCE_PORT=$((8888 + instance_id))
    export INSTANCE_SUFFIX="_${instance_id}"
    export SIM_PID_FILE="$(sim_pid_file_for "$instance_id")"
    export SIM_LAUNCH_LOG="/tmp/acrobatic_training_launch_${instance_id}.log"
    if [[ "$instance_id" != "0" ]]; then
        export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
    fi
    return 0
}

select_instance "${SIM_INSTANCE_ID:-0}" || return 1

#: Instance discovery. An instance exists when its PID file lists at least one live process.
list_instance_ids() {
    local pid_file
    local instance_id
    for pid_file in /tmp/sim_pids_*.txt; do
        [[ -e "$pid_file" ]] || continue
        instance_id="${pid_file#/tmp/sim_pids_}"
        instance_id="${instance_id%.txt}"
        [[ "$instance_id" =~ ^[0-9]+$ ]] && echo "$instance_id"
    done | sort -n
}

instance_is_running() {
    local pid_file
    local process_id
    pid_file="$(sim_pid_file_for "$1")"
    [[ -f "$pid_file" ]] || return 1
    while read -r process_id; do
        if [[ -n "$process_id" ]] && kill -0 "$process_id" 2>/dev/null; then
            return 0
        fi
    done < "$pid_file"
    return 1
}

running_instance_ids() {
    local instance_id
    for instance_id in $(list_instance_ids); do
        instance_is_running "$instance_id" && echo "$instance_id"
    done
}

#: Process helpers. Same arguments as pgrep (-f <pattern> or -x <name>), but only the processes that were
# started with the CURRENT SIM_INSTANCE_ID (read from /proc/<pid>/environ).
instance_pids() {
    local process_id
    while read -r process_id; do
        [[ -z "$process_id" ]] && continue
        if tr '\0' '\n' < "/proc/$process_id/environ" 2>/dev/null | grep -qx "SIM_INSTANCE_ID=${SIM_INSTANCE_ID}"; then
            echo "$process_id"
        fi
    done < <(pgrep "$@")
}

instance_has() {
    [[ -n "$(instance_pids "$@")" ]]
}

# instance_signal <kill option, e.g. -INT> <pgrep arguments>
instance_signal() {
    local signal_option="$1"
    shift
    local process_id
    while read -r process_id; do
        kill "$signal_option" "$process_id" 2>/dev/null
    done < <(instance_pids "$@")
}

#: CPU pinning
physical_core_count() {
    lscpu -p=CORE | grep -v '^#' | sort -u | wc -l
}

# cpus_of_core_index <index>: the logical CPUs of the index-th physical core (0-based), for example "2,3".
cpus_of_core_index() {
    lscpu -p=CORE,CPU | grep -v '^#' | sort -t, -k1,1n -k2,2n | awk -F, -v wanted="$1" '
        !($1 in seen) { seen[$1] = 1; order[++core_total] = $1 }
        { cpus[$1] = cpus[$1] (cpus[$1] == "" ? "" : ",") $2 }
        END { if (wanted + 1 <= core_total) print cpus[order[wanted + 1]] }'
}

# Instance k gets PIN_CORES_PER_INSTANCE physical cores (default 1), starting after PIN_RESERVED_CORES (default 0).
# With more instances than cores they wrap around and share cores. Instance 0 is never pinned.
cpu_list_for_instance() {
    local instance_id="$1"
    if [[ -n "${SIM_CPU_LIST:-}" ]]; then
        echo "$SIM_CPU_LIST"
        return 0
    fi

    #: Unpinned by default
    [[ "${PIN_CPUS:-0}" == "1" ]] || return 0

    if [[ "$instance_id" == "0" ]]; then
        return 0
    fi
    local reserved_cores="${PIN_RESERVED_CORES:-0}"
    local cores_per_instance="${PIN_CORES_PER_INSTANCE:-1}"
    local usable_core_count=$(( $(physical_core_count) - reserved_cores ))
    local core_offset
    local core_index
    local cpu_lists=()
    for ((core_offset = 0; core_offset < cores_per_instance; core_offset++)); do
        core_index=$(( reserved_cores + ((instance_id - 1) * cores_per_instance + core_offset) % usable_core_count ))
        cpu_lists+=("$(cpus_of_core_index "$core_index")")
    done
    local IFS=,
    echo "${cpu_lists[*]}"
}

# Unpinned by default. PIN_RESERVED_CORES=N pins the learner to the first N cores, LEARNER_CPU_LIST overrides.
learner_cpu_list() {
    if [[ -n "${LEARNER_CPU_LIST:-}" ]]; then
        echo "$LEARNER_CPU_LIST"
        return 0
    fi
    local reserved_cores="${PIN_RESERVED_CORES:-0}"
    local core_index
    local cpu_lists=()
    for ((core_index = 0; core_index < reserved_cores; core_index++)); do
        cpu_lists+=("$(cpus_of_core_index "$core_index")")
    done
    local IFS=,
    echo "${cpu_lists[*]}"
}

# pin_current_process <cpu list>: pins this shell. Everything it starts afterwards inherits the pinning.
pin_current_process() {
    local cpu_list="$1"
    [[ -z "$cpu_list" ]] && return 0
    taskset -cp "$cpu_list" $$ > /dev/null && echo "[PIN] process $$ pinned to CPUs $cpu_list"
}

#: Communication
export GZ_IP=127.0.0.1
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=SHM,UDPv4

#: ROS2
export RCUTILS_COLORIZED_OUTPUT=1
export RCUTILS_CONSOLE_OUTPUT_FORMAT="{date_time_with_ms} [{severity}]—"$'\033[30;47m'"{name}"$'\033[0m'":\n{message}\n"

#: NAME
export WORLD_NAME="training_ground"
# export WORLD_NAME="grasslands"
# export WORLD_NAME="obstacle_tunnel"

export DRONE_NAME="alpha_minus_1"
# export DRONE_NAME="alpha_minus_2"
# export DRONE_NAME="standard_vtol"
# export DRONE_NAME="tiltrotor"
# export DRONE_NAME="x500"

export RECORDED_MANUEVER_NAME="obstacle_tunnel_demo"

#: PATH
export RECORD_STORAGE_PATH="$HOME/MyCode/Project/Drone/AIBrain/datasets/acrobatic_oa_dataset/obstacle_tunnel"
export DRONE_MODEL_SDF_PATH="$HOME/MyCode/Project/Drone/Gazebo/models/alpha_minus_1/model.sdf"
export SIMULATION_SCRIPTS_PATH="$HOME/MyCode/Project/Drone/ROS2/scripts"
export ACROBATIC_OA_AI_CONFIG="$HOME/MyCode/Project/Drone/AI_Core/configs/current.toml"

#: OTHERS
export LOG_FILE_FORMAT='%Y-%m-%d_%H:%M:%S'

#: Gazebo process patterns (the launcher adds options such as "-v 3", so don't pin the position of -r)
export GAZEBO_SERVER_PATTERN='gz sim .* -s$'
export GAZEBO_CLIENT_PATTERN='gz sim -g$'

export LAUNCH_FILE_PATTERN='ros2 launch launch_utils'
export NODE_PROCESS_PATTERN='ros-args|static_transform_publisher'