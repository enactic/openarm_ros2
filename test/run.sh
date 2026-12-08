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

set -eu

if [ $# -ne 1 ]; then
    echo "Usage: $0 build_dir"
    echo " e.g.: $0 /tmp/openarm_ros2.build"
    exit 1
fi

source_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build_dir="$1"

# Build out of the source tree so that build/, install/ and log/
# aren't created in the source tree. pytest also writes
# test/__pycache__/ without PYTHONDONTWRITEBYTECODE.
export PYTHONDONTWRITEBYTECODE=1
# Keep the launched nodes away from other ROS nodes on the network, such
# as a real OpenArm's controller manager.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p "${build_dir}"
cd "${build_dir}"

# GitHub Actions runs steps in the container without its entrypoint, so
# set up ROS here.
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u
# .ci/ has the dependencies that rosdep can't install:
# openarm_description and openarm_can. colcon skips hidden
# directories, so list them explicitly.
colcon build --base-paths "${source_dir}" "${source_dir}"/.ci/*
set +u
source install/setup.bash
set -u
# Run only our pytest tests. ament_lint_auto also registers
# ament_lint_common linters but we use pre-commit for lint. The tests
# must not run in parallel because they launch the same nodes. RViz
# needs a display.
xvfb-run --auto-servernum colcon test \
    --base-paths "${source_dir}" \
    --executor sequential \
    --event-handlers console_direct+ \
    --ctest-args -L pytest
colcon test-result --verbose
