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
# usage: smoke_test.sh <image> [rmw]
# Does the server in this image receive a message that another container publishes?
set -eu
image=$1 rmw=${2:-rmw_fastrtps_cpp} id=smoke_$$
opts=(--network host -e ROS_DOMAIN_ID=$((RANDOM % 90 + 10)) -e "RMW_IMPLEMENTATION=$rmw")
trap 'docker rm -f $id-server $id-pub $id-router >/dev/null 2>&1 || true' EXIT
ros() { docker run -d --name "$id-$1" "${opts[@]}" "$image" bash -c "source /opt/ros/\$ROS_DISTRO/setup.bash && exec $2" >/dev/null; }

[ "$rmw" != rmw_zenoh_cpp ] || ros router "ros2 run rmw_zenoh_cpp rmw_zenohd"
ros pub "ros2 topic pub -r 5 /$id std_msgs/msg/String '{data: hello_$id}'"

coproc server { docker run -i --name "$id-server" --read-only --tmpfs /tmp --tmpfs /root/.ros "${opts[@]}" "$image"; }
send() { echo "{\"jsonrpc\":\"2.0\",$1}" >&"${server[1]}"; }
send '"id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"smoke","version":"0"}}'
send '"method":"notifications/initialized"'
while [ $SECONDS -lt 180 ] && read -r -t $((180 - SECONDS)) reply <&"${server[0]}"; do
  case $reply in *"hello_$id"*'"isError":false'*) echo "$image receives messages with $rmw"; exit 0 ;; esac
  sleep 1 # not discovered yet: ask again
  send '"id":2,"method":"tools/call","params":{"name":"ros2_topic_subscribe","arguments":{"topic_name":"/'"$id"'","message_limit":1,"duration":5}}'
done
echo "$image receives no messages with $rmw; last reply: ${reply:-none}" >&2
exit 1
