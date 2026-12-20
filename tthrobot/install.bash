#!/usr/bin/env bash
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

set -e

function show_help {
    echo "Usage: $(basename "$0") [OPTIONS]"
    echo
    echo "Install tthrobot hardware dependencies (4WD + STM32 UART + Slamtec C1)."
    echo
    echo "Options:"
    echo "  -b, --base <type>       Robot base type (default: 4wd; valid: 4wd)"
    echo "  -l, --laser <sensor>    Laser sensor driver (default: c1; valid: c1)"
    echo "  -w, --workspace <path>  Target workspace path (default: \$HOME/tthrobot_ws)"
    echo "      --exclude-udev      Skip udev rule installation (e.g. for Docker builds)"
    echo "      --udev-only         Only install sllidar udev rules"
    echo "  -h, --help              Show this help message and exit"
}

BASE="4wd"
LASER_SENSOR="c1"
EXCLUDE_UDEV=false
UDEV_ONLY=false
WORKSPACE="${HOME}/tthrobot_ws"

while [[ "$#" -gt 0 ]]; do
    case $1 in
        --base|-b)      BASE="$2"; shift ;;
        --laser|-l)     LASER_SENSOR="$2"; shift ;;
        --workspace|-w) WORKSPACE="$2"; shift ;;
        --exclude-udev) EXCLUDE_UDEV=true ;;
        --udev-only)    UDEV_ONLY=true ;;
        --help|-h)      show_help; exit 0 ;;
        *) echo "Unknown argument: $1"; show_help; exit 1 ;;
    esac
    shift
done

if [ "$EXCLUDE_UDEV" = "true" ] && [ "$UDEV_ONLY" = "true" ]; then
    echo "Error: --exclude-udev and --udev-only are mutually exclusive."
    exit 1
fi

if [ "$BASE" != "4wd" ]; then
    echo "Invalid base '$BASE'. Only '4wd' is configured."
    exit 1
fi

if [ "$LASER_SENSOR" != "c1" ]; then
    echo "Invalid laser '$LASER_SENSOR'. Only 'c1' is configured."
    exit 1
fi

function install_udev_c1 {
    if [ ! -d "$WORKSPACE/src/sllidar_ros2" ]; then
        mkdir -p "$WORKSPACE/src"
        git clone https://github.com/Slamtec/sllidar_ros2.git "$WORKSPACE/src/sllidar_ros2"
    fi
    sudo cp "$WORKSPACE/src/sllidar_ros2/scripts/rplidar.rules" /etc/udev/rules.d/
    sudo udevadm control --reload-rules && sudo udevadm trigger || true
}

if [ "$UDEV_ONLY" = "true" ]; then
    install_udev_c1
    echo "UDEV RULES INSTALLED."
    exit 0
fi

ROSDISTRO="$(printenv ROS_DISTRO || true)"
if [[ -z "$ROSDISTRO" || "$ROSDISTRO" == "<unknown>" ]]; then
    echo "No ROS2 distro detected. Source /opt/ros/<ros_distro>/setup.bash first."
    exit 1
fi

mkdir -p "$WORKSPACE/src"
if [ ! -d "$WORKSPACE/src/sllidar_ros2" ]; then
    git clone https://github.com/Slamtec/sllidar_ros2.git "$WORKSPACE/src/sllidar_ros2"
fi

if [ "$EXCLUDE_UDEV" != "true" ]; then
    install_udev_c1
fi

cd "$WORKSPACE"
source "/opt/ros/$ROSDISTRO/setup.bash"
rosdep update --rosdistro="$ROSDISTRO"
rosdep install --rosdistro="$ROSDISTRO" --from-paths src -iry
colcon build

echo "INSTALLATION DONE."
