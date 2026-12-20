# Copyright (c) 2026 tthrobot contributors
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
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            name='conf_thres',
            default_value='0.12',
            description='Detection confidence threshold'
        ),
        DeclareLaunchArgument(
            name='confirm_window',
            default_value='3',
            description='Sliding window size for fire alert confirmation'
        ),
        DeclareLaunchArgument(
            name='confirm_hits',
            default_value='1',
            description='Minimum fire detections inside confirm_window to trigger alert'
        ),
        DeclareLaunchArgument(
            name='classes',
            default_value='fire,smoke',
            description='Comma-separated class names matching model output order'
        ),
        DeclareLaunchArgument(
            name='alert_classes',
            default_value='fire',
            description='Comma-separated class names that trigger fire alert'
        ),
        DeclareLaunchArgument(
            name='core_mask',
            default_value='0_1_2',
            description='RK3588 NPU core mask (auto, 0, 1, 2, 0_1, 0_1_2)'
        ),
        DeclareLaunchArgument(
            name='stop_patrol_on_fire',
            default_value='false',
            description='Automatically call /patrol/stop when fire is confirmed'
        ),
        DeclareLaunchArgument(
            name='sim',
            default_value='false',
            description='Enable use_sim_time'
        ),
        Node(
            package='tthrobot_bringup',
            executable='fire_detector.py',
            name='fire_detector',
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(LaunchConfiguration('sim'), value_type=bool),
                'conf_thres': ParameterValue(LaunchConfiguration('conf_thres'), value_type=float),
                'confirm_window': ParameterValue(LaunchConfiguration('confirm_window'), value_type=int),
                'confirm_hits': ParameterValue(LaunchConfiguration('confirm_hits'), value_type=int),
                'classes': ParameterValue(LaunchConfiguration('classes'), value_type=str),
                'alert_classes': ParameterValue(LaunchConfiguration('alert_classes'), value_type=str),
                'core_mask': ParameterValue(LaunchConfiguration('core_mask'), value_type=str),
                'stop_patrol_on_fire': ParameterValue(LaunchConfiguration('stop_patrol_on_fire'), value_type=bool),
            }]
        ),
    ])
