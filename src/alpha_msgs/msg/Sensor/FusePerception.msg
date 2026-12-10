# Internal Odometry in ROS2 frame ENU and FLU

std_msgs/Header header

# Position ENU
float32[3] position_enu

# Quaternion wxyz, directly from PX4 standard, same with Eigen
float32[4] quaternion_wxyz

# Linear velocity ENU
float32[3] velocity_enu

# Linear velocity FLU
float32[3] velocity_flu

# Angular velocity ENU
float32[3] sweep_enu

# Angular velocity FLU
float32[3] sweep_flu
