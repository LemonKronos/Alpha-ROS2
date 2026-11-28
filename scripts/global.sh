#!/bin/bash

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
export ACROBATIC_OA_RESUME_CHECKPOINT="$HOME/MyCode/Project/Drone/AI_Core/checkpoints/last.pt"
export ACROBATIC_OA_EVALUATION_CHECKPOINT="$HOME/MyCode/Project/Drone/AI_Core/checkpoints/last.pt"

#: OTHERS
export LOG_FILE_FORMAT='%Y-%m-%d_%H:%M:%S'