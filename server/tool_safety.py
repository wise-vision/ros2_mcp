#
#  Copyright (C) 2026 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""Safety classification of every registered tool; checked by tests/tool_safety_test.py."""

MUTATING_TOOLS: frozenset[str] = frozenset(
    {
        "ros2_topic_publish",
        "ros2_publish_multiple_topics",
        "ros2_service_call",
        "ros2_send_action_goal",
        "ros2_cancel_action_goal",
    }
)

READ_ONLY_TOOLS: frozenset[str] = frozenset(
    {
        "ros2_topic_list",
        "ros2_service_list",
        "ros2_interface_list",
        "ros2_topic_subscribe",
        "ros2_subscribe_multiple_topics",
        "ros2_get_message_fields",
        # Queries stored messages via /get_messages only.
        "ros2_get_messages_stored_in_influx_data_base",
        "ros2_list_actions",
        "ros2_action_request_result",
        "ros2_action_subscribe_feedback",
        "ros2_action_subscribe_status",
        "ros2_get_map_as_image",
        "ros2_get_pointcloud_as_bev",
        "ros2_viewer_app",
        "ros2_viewer_config",
        "ros2_stream_start",
        "ros2_stream_next",
        "ros2_stream_next_image",
        "ros2_stream_stop",
    }
)


def is_mutating(name: str) -> bool:
    return name in MUTATING_TOOLS
