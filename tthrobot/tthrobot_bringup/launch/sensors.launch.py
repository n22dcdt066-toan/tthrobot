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

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    laser_sensor_name = os.getenv('TTHROBOT_LASER_SENSOR', 'c1') or 'c1'
    depth_sensor_name = os.getenv('TTHROBOT_DEPTH_SENSOR', '')

    laser_launch_path = PathJoinSubstitution(
        [FindPackageShare('tthrobot_bringup'), 'launch', 'lasers.launch.py']
    )

    astra_launch_path = PathJoinSubstitution(
        [FindPackageShare('astra_camera'), 'launch', 'astra_pro.launch.xml']
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(laser_launch_path),
            launch_arguments={'sensor': laser_sensor_name}.items()
        ),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(astra_launch_path),
            condition=IfCondition(PythonExpression(['"astra" == "', depth_sensor_name, '"'])),
            launch_arguments={
                'camera_name': 'camera',
                'depth_width': '320',
                'depth_height': '240',
                'depth_fps': '30',
                'enable_depth': 'true',
                'enable_point_cloud': 'true',
                'enable_colored_point_cloud': 'false',
                'enable_color': 'true',
                'color_width': '320',
                'color_height': '240',
                'color_fps': '15',
                'enable_ir': 'false',
                'publish_tf': 'true',
                'tf_publish_rate': '0.0',
                'point_cloud_qos': 'sensor_data',
            }.items()
        ),
    ])
