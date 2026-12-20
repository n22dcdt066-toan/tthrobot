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

import glob
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _detect_lidar_port():
    if os.path.exists('/dev/rplidar'):
        return '/dev/rplidar'
    cp210_ports = sorted(glob.glob('/dev/serial/by-id/*CP210*'))
    if cp210_ports:
        return cp210_ports[0]
    return '/dev/ttyUSB0'


def launch_sllidar(context, *args, **kwargs):
    lidar_str = context.perform_substitution(LaunchConfiguration('sensor'))
    serial_port = _detect_lidar_port()
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('sllidar_ros2'), 'launch', f'sllidar_{lidar_str}_launch.py']
        )),
        launch_arguments={
            'serial_port': serial_port,
            'frame_id': LaunchConfiguration('frame_id'),
        }.items()
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            name='sensor',
            default_value='c1',
            description='Slamtec SLLidar sensor model',
            choices=['c1']
        ),

        DeclareLaunchArgument(
            name='frame_id',
            default_value='laser',
            description='Laser Frame ID'
        ),

        OpaqueFunction(function=launch_sllidar)
    ])
