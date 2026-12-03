#!/bin/bash
#
# Copyright 2026 Enactic, Inc.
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

# Install the dependencies for test/run.sh into a ros:jazzy container.
# Put openarm_description and openarm_can into .ci/ before running this.

set -eux

source_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

apt-get update
# test/run.sh uses xvfb-run because RViz needs a display.
apt-get install -y xvfb
rosdep update --rosdistro "${ROS_DISTRO}"
# ros_gz is only for openarm_description's Gazebo launch files.
rosdep install \
    -y \
    --from-paths "${source_dir}" "${source_dir}/.ci" \
    --ignore-src \
    --skip-keys ros_gz
