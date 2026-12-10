import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.substitutions import LaunchLogDir
from launch_ros.actions import Node

def generate_launch_description():
    static_tf_path = os.path.join(os.path.dirname(__file__), 'static_tf_launch.py')
    spatial_observation_path = os.path.join(os.path.dirname(__file__), 'spatial_observation.py')

    training_params = os.path.join(
        get_package_share_directory('global_utils'),
        'config',
        'acrobatic_training.yaml'
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            name='ROS_LOG_DIR',
            value=LaunchLogDir()
        ),
        # IncludeLaunchDescription(PythonLaunchDescriptionSource(static_tf_path)),
        # IncludeLaunchDescription(PythonLaunchDescriptionSource(spatial_observation_path)),
        Node(
            package='finalize_control',
            executable='finalize_control',
            name='finalize_control',
            output='screen',
            arguments=['--ros-args', '--log-level', 'error'],
            parameters=[training_params]
        ),
        Node(
            package='fuse_perception',
            executable='fuse_perception',
            name='fuse_perception',
            output='screen',
            arguments=['--ros-args', '--log-level', 'error']
        ),
         Node(
            package='contact_parser',
            executable='contact_parser',
            name='contact_parser',
            output='screen',
            arguments=['--ros-args', '--log-level', 'error']
        ),
        Node(
            package='px4_emulator_in',
            executable='px4_emulator_in',
            name='px4_emulator_in',
            arguments=['--ros-args', '--log-level', 'error']
        ),
        Node(
            package='px4_emulator_out',
            executable='px4_emulator_out',
            name='px4_emulator_out',
            arguments=['--ros-args', '--log-level', 'error']
        ),
        #! Do not include this, currently acrobatic oa mean to be isolated
        # Node(
        #     package='acrobatic_oa',
        #     executable='acrobatic_oa',
        #     name='acrobatic_oa',
        #     # arguments=['--ros-args', '--log-level', 'error'],
        #     parameters=[training_params]
        # )
    ])
