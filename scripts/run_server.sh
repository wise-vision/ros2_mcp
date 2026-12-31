#!/usr/bin/env bash
#
#  Copyright (C) 2026 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
# Run from the synced venv directly so --read-only containers need no writable uv cache.
if [ -z "${ROS_DISTRO:-}" ]; then
  echo "run_server.sh: ROS_DISTRO is not set; run it in the ros2_mcp image (based on ros:<distro>)" >&2
  exit 1
fi

# shellcheck disable=SC1090,SC1091
source "/opt/ros/${ROS_DISTRO}/setup.bash" || exit 1
# shellcheck disable=SC1091
source /root/wisevision_ws/install/setup.bash || exit 1
if [ -f /app/custom_msgs/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /app/custom_msgs/install/setup.bash || exit 1
fi
cd /app || exit 1
exec /app/.venv/bin/mcp_ros_2_server "$@"
