# Copyright (c) 2021 Juan Miguel Jimeno
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ekf_config_path = PathJoinSubstitution(
        [FindPackageShare('tthrobot_base'), 'config', 'ekf.yaml']
    )

    default_robot_launch_path = PathJoinSubstitution(
        [FindPackageShare('tthrobot_bringup'), 'launch', 'default_robot.launch.py']
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            name='base_serial_port',
            default_value='/dev/ttyS2',
            description='Linorobot Base Serial Port'
        ),

        DeclareLaunchArgument(
            name='odom_topic',
            default_value='/odom',
            description='EKF out odometry topic'
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config_path],
            remappings=[('odometry/filtered', LaunchConfiguration('odom_topic'))]
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(default_robot_launch_path),
            launch_arguments={
                'base_serial_port': LaunchConfiguration('base_serial_port')
            }.items()
        ),
    ])
