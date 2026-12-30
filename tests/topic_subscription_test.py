#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#

import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
from std_msgs.msg import String

from server import ros2_manager, tools_ros2


@pytest.fixture
def subscription(monkeypatch):
    node, executor = MagicMock(), MagicMock()
    monkeypatch.setattr(ros2_manager.rclpy, "ok", lambda: True)
    monkeypatch.setattr(ros2_manager, "Node", lambda name: node)
    monkeypatch.setattr(
        ros2_manager, "SingleThreadedExecutor", lambda context: executor
    )
    monkeypatch.setattr(ros2_manager, "ServiceNode", MagicMock())
    manager = ros2_manager.ROS2Manager()
    manager.node.get_topic_names_and_types.return_value = [
        ("/pose", ["std_msgs/msg/String"])
    ]
    yield manager, node, executor
    node.create_subscription.assert_called_once()
    executor.remove_node.assert_called_once_with(node)
    executor.shutdown.assert_called_once()
    node.destroy_node.assert_called_once()


@pytest.mark.parametrize(
    "match_at, sample_at, duration, wait, source",
    [
        (0.3, 0.5, 0.25, 0.3, "matched"),  # Match after the original deadline.
        (0.2, 0.4, 0.25, 0.2, "graph"),  # Humble has no subscription count API.
        (0.0, 0.1, 0.25, 0.0, "matched"),
        (0.2, 0.1, None, 0.1, "matched"),  # Callback before the next count update.
        (0.0, None, 0.25, 0.0, "matched"),  # Matched, but silent.
        (None, None, 0.25, 0.55, "matched"),  # Discovery expires between polls.
    ],
)
def test_topic_subscription_window(
    monkeypatch, subscription, match_at, sample_at, duration, wait, source
):
    now = 0.0
    manager, node, executor = subscription

    def publishers():
        return int(match_at is not None and now >= match_at)

    def spin_once(timeout_sec):
        nonlocal now
        assert 0 < timeout_sec <= 0.1
        now += timeout_sec
        assert now <= 1.0, "subscription did not stop"
        if sample_at is not None and now >= sample_at:
            callback = node.create_subscription.call_args.args[2]
            callback(String(data="pose=42"))

    executor.spin_once.side_effect = spin_once
    node.count_publishers.side_effect = lambda topic: publishers()
    node.create_subscription.return_value = (
        SimpleNamespace(get_publisher_count=publishers)
        if source == "matched"
        else object()
    )
    monkeypatch.setenv("MCP_ROS_SUBSCRIBE_DISCOVERY_SEC", "0.55")
    monkeypatch.setattr(time, "time", lambda: now)
    monkeypatch.setattr(time, "monotonic", lambda: now)
    result = manager.subscribe_topic("/pose", duration=duration, message_limit=1)

    assert result["count"] == len(result["messages"]) == int(sample_at is not None)
    assert now == pytest.approx(sample_at if sample_at is not None else wait + duration)
    assert result["discovery_wait_s"] == pytest.approx(wait)
    assert result["publisher_count"] == publishers()
    assert result["publisher_count_source"] == source

    ros = MagicMock()
    ros.subscribe_topic.return_value = result
    monkeypatch.setattr(tools_ros2, "get_ros", lambda: ros)
    reply = tools_ros2.ROS2TopicSubscribe().run_tool({"topic_name": "/pose"})
    assert f"publisher_count={publishers()} ({source})" in reply[0].text
    assert f"discovery_wait_s={wait}" in reply[0].text
    if sample_at is not None:
        assert "pose=42" in reply[1].text


@pytest.mark.parametrize(
    "initial_count, expected", [(1, 1), (RuntimeError("count unavailable"), None)]
)
def test_keep_messages_when_publisher_count_becomes_unavailable(
    subscription, initial_count, expected
):
    manager, node, executor = subscription
    count = node.create_subscription.return_value.get_publisher_count
    count.side_effect = [initial_count, RuntimeError("publisher gone")]

    def deliver(timeout_sec):
        callback = node.create_subscription.call_args.args[2]
        callback(String(data=f"pose={executor.spin_once.call_count}"))

    executor.spin_once.side_effect = deliver
    result = manager.subscribe_topic("/pose", message_limit=2)
    assert result["messages"] == [
        manager.serialize_msg(String(data="pose=1")),
        manager.serialize_msg(String(data="pose=2")),
    ]
    assert result["publisher_count"] == expected
