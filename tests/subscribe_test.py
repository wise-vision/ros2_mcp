#!/usr/bin/env python3
#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""A new subscription is connected before its receive window counts, with the QoS the publishers call for.

The window logic runs on a virtual clock. Real nodes show only what needs DDS.
"""

import subprocess
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import pytest
from rclpy.qos import QoSDurabilityPolicy, QoSPresetProfiles, QoSProfile, QoSReliabilityPolicy
from rclpy.subscription import Subscription
from ros_helpers import wait_for, within
from std_msgs.msg import String

from server import ros2_manager, tools_ros2, tools_ros2_extended
from server.ros2_manager_extended import ExtendedROS2Manager

WAIT_ENV = "MCP_ROS_SUBSCRIBE_DISCOVERY_SEC"
BEST_EFFORT = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)
LATCHED = QoSProfile(
    depth=5, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
)


@pytest.fixture(autouse=True)
def _default_wait(monkeypatch):
    monkeypatch.delenv(WAIT_ENV, raising=False)


# --- the window, on a virtual clock -------------------------------------------------------------------


@pytest.fixture
def subscription(monkeypatch):
    node, executor = MagicMock(), MagicMock()
    monkeypatch.setattr(ros2_manager.rclpy, "ok", lambda: True)
    monkeypatch.setattr(ros2_manager, "Node", lambda name: node)
    monkeypatch.setattr(ros2_manager, "SingleThreadedExecutor", lambda context: executor)
    monkeypatch.setattr(ros2_manager, "ServiceNode", MagicMock())
    manager = ros2_manager.ROS2Manager()
    manager.node.get_topic_names_and_types.return_value = [("/pose", ["std_msgs/msg/String"])]
    yield manager, node, executor
    node.create_subscription.assert_called_once()
    executor.remove_node.assert_called_once_with(node)
    executor.shutdown.assert_called_once()
    node.destroy_node.assert_called_once()


# match: when the publisher appears; sample: when its message arrives; limit: the setting of the discovery
# wait; wait: how long it took; end: when the call returns. "graph" is Humble, without a match count.
@pytest.mark.parametrize(
    "match, sample, duration, limit, source, wait, end",
    [
        (0.3, 0.5, 0.25, 0.55, "matched", 0.3, 0.5),  # matched after a window counted from the call
        (0.2, 0.4, 0.25, 0.55, "graph", 0.2, 0.4),
        (0.0, 0.1, 0.25, 0.55, "matched", 0.0, 0.1),
        (0.2, 0.1, None, 0.55, "matched", 0.1, 0.1),  # a message before the next count
        (0.0, None, 0.25, 0.55, "matched", 0.0, 0.25),  # connected but silent
        (None, None, 0.25, 0.55, "matched", 0.55, 0.8),  # nobody: the wait runs out between polls
        (0.0, 0.4, 0.02, 5, "graph", 0.0, 0.4),  # a visible publisher is given time to connect
        (0.0, None, 0.2, 5, "graph", 0.0, 1.2),  # and a silent one costs only that time
        (0.3, 0.5, 2.0, 0, "matched", 0.0, 0.5),  # no wait: one found in the window is counted
    ],
)
def test_topic_subscription_window(monkeypatch, subscription, match, sample, duration, limit, source, wait, end):
    now = 0.0
    manager, node, executor = subscription

    def publishers():
        return int(match is not None and now >= match)

    def spin_once(timeout_sec):
        nonlocal now
        assert 0 < timeout_sec <= 0.1
        now += timeout_sec
        assert now <= 2.0, "subscription did not stop"
        if sample is not None and now >= sample:
            callback = node.create_subscription.call_args.args[2]
            callback(String(data="pose=42"))

    executor.spin_once.side_effect = spin_once
    node.count_publishers.side_effect = lambda topic: publishers()
    node.create_subscription.return_value = (
        SimpleNamespace(get_publisher_count=publishers) if source == "matched" else object()
    )
    monkeypatch.setenv(WAIT_ENV, str(limit))
    monkeypatch.setattr(time, "time", lambda: now)
    monkeypatch.setattr(time, "monotonic", lambda: now)
    result = manager.subscribe_topic("/pose", duration=duration, message_limit=1)

    assert result["count"] == len(result["messages"]) == int(sample is not None)
    assert now == pytest.approx(end)
    assert result["discovery_wait_s"] == pytest.approx(wait)
    assert result["publisher_count"] == publishers()
    assert result["publisher_count_source"] == source

    ros = MagicMock()
    ros.subscribe_topic.return_value = result
    monkeypatch.setattr(tools_ros2, "get_ros", lambda: ros)
    reply = tools_ros2.ROS2TopicSubscribe().run_tool({"topic_name": "/pose"})
    assert f"publisher_count={publishers()} ({source})" in reply[0].text
    assert f"discovery_wait_s={wait}" in reply[0].text
    if sample is not None:
        assert "pose=42" in reply[1].text


@pytest.mark.parametrize("initial_count, expected", [(1, 1), (RuntimeError("count unavailable"), None)])
def test_keep_messages_when_publisher_count_becomes_unavailable(subscription, initial_count, expected):
    manager, node, executor = subscription
    node.count_publishers.side_effect = RuntimeError("graph unavailable")  # must not hold up delivery
    count = node.create_subscription.return_value.get_publisher_count
    count.side_effect = [initial_count, RuntimeError("publisher gone")]

    def deliver(timeout_sec):
        callback = node.create_subscription.call_args.args[2]
        callback(String(data=f"pose={executor.spin_once.call_count}"))

    executor.spin_once.side_effect = deliver
    result = manager.subscribe_topic("/pose", message_limit=2)
    assert result["messages"] == [manager.serialize_msg(String(data=f"pose={n}")) for n in (1, 2)]
    assert result["publisher_count"] == expected
    assert result["discovery_wait_s"] < 1.0


# --- real nodes ---------------------------------------------------------------------------------------


@pytest.fixture
def reliable_default(monkeypatch):
    """What SYSTEM_DEFAULT means for a subscription under Cyclone DDS. Fast DDS makes it best effort, which would
    connect to a best-effort publisher by luck."""
    monkeypatch.setattr(ros2_manager, "_fresh_default_qos", lambda: QoSProfile(depth=10))


def _list_topic(manager, peer, topic):
    """Make the topic visible without publishing on it."""
    peer.node.create_subscription(String, topic, lambda _m: None, 10)
    wait_for(lambda: topic in dict(manager.node.get_topic_names_and_types()), f"{topic} showed up")


def _tick(node, topic, period=0.1, qos=10):
    publisher = node.create_publisher(String, topic, qos)
    node.create_timer(period, lambda: publisher.publish(String(data="tick")))


LATE_NODE = """
import sys, time
import rclpy
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

kind, topic = sys.argv[1:]
time.sleep(1.0)  # it starts late
rclpy.init()
node = rclpy.create_node("late_" + kind)
if kind == "camera":
    pub = node.create_publisher(String, topic, QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT))
    node.create_timer(0.1, lambda: pub.publish(String(data="tick")))
else:
    pub = node.create_publisher(String, topic, QoSProfile(depth=5, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
    pub.publish(String(data="only one"))
rclpy.spin(node)
"""


@pytest.fixture
def late_node():
    """A robot node that starts after the call, in a process of its own: when publisher and subscriber share one, Fast
    DDS sometimes never connects them."""
    processes = []
    yield lambda *args: processes.append(subprocess.Popen([sys.executable, "-c", LATE_NODE, *args]))
    for process in processes:
        process.kill()
        process.wait()


def test_a_late_best_effort_publisher_is_heard(manager, peer, reliable_default, late_node, monkeypatch):
    """Cameras and lidars publish best effort; a reliable subscription never connects to them."""
    monkeypatch.setenv(WAIT_ENV, "20")
    _list_topic(manager, peer, "/late_sensor")
    late_node("camera", "/late_sensor")
    result = manager.subscribe_topic("/late_sensor", duration=15.0, message_limit=1)
    assert result["count"] == 1 and result["publisher_count"] >= 1, result
    assert result["discovery_wait_s"] >= 0.5, result


def test_the_latched_message_of_a_node_that_starts_late_is_delivered(manager, peer, late_node, monkeypatch):
    """A map server publishes once, before anyone has discovered it."""
    monkeypatch.setenv(WAIT_ENV, "20")
    _list_topic(manager, peer, "/late_map")
    late_node("map", "/late_map")
    assert manager.subscribe_topic("/late_map", duration=15.0, message_limit=1)["count"] == 1


def test_a_latched_publisher_that_appears_in_the_window_gets_a_latched_subscription(
    manager, peer, reliable_default, monkeypatch
):
    """Seen from another node: delivery alone proves nothing, Fast DDS often hands an old message to a volatile
    subscription too."""
    monkeypatch.setenv(WAIT_ENV, "0")
    _list_topic(manager, peer, "/late_latched")

    def durabilities():
        infos = peer.node.get_subscriptions_info_by_topic("/late_latched")
        return {i.qos_profile.durability for i in infos if i.node_name != peer.node.get_name()}

    call = threading.Thread(
        target=lambda: manager.subscribe_topic("/late_latched", duration=20.0, message_limit=1), daemon=True
    )
    call.start()
    try:
        wait_for(durabilities, "the subscription appeared")
        publisher = peer.node.create_publisher(String, "/late_latched", LATCHED)
        wait_for(lambda: QoSDurabilityPolicy.TRANSIENT_LOCAL in durabilities(), "the subscription turned latched")
        publisher.publish(String(data="map"))  # ends the call early
    finally:
        call.join(25.0)
    assert not call.is_alive()


def test_without_a_match_count_a_visible_publisher_is_still_given_time(manager, peer, monkeypatch):
    """Humble: the publisher is visible at once, so waiting for visibility alone waits for nothing."""
    for cls in Subscription.__mro__:  # Lyrical inherits it from a base class
        if "get_publisher_count" in vars(cls):
            monkeypatch.delattr(cls, "get_publisher_count")
    assert not hasattr(Subscription, "get_publisher_count")
    _tick(peer.node, "/slow_ticks", period=0.4)
    wait_for(lambda: manager.node.count_publishers("/slow_ticks"), "the publisher showed up")

    assert manager.subscribe_topic("/slow_ticks", duration=0.02, message_limit=1)["count"] == 1


def test_a_topic_nobody_publishes_does_not_eat_the_window_of_the_others(manager, peer):
    _tick(peer.node, "/busy", period=0.05)
    _list_topic(manager, peer, "/empty")
    wait_for(lambda: manager.node.count_publishers("/busy"), "the publisher showed up")

    with patch.object(tools_ros2_extended, "get_ros_extended", lambda: ExtendedROS2Manager(manager)):
        content = tools_ros2_extended.SubscribeMultipleTopicsTool().run_tool(
            {"topics": [{"name": "/empty", "duration": 0.5}, {"name": "/busy", "duration": 0.5}]}
        )

    summaries = [c.text for c in content if "messages received" in getattr(c, "text", "")]
    empty, busy = sorted(summaries, key=lambda text: "[/busy]" in text)
    assert "[/empty] 0 messages" in empty and "publisher_count=0" in empty, empty
    assert "discovery_wait_s=" in empty and "discovery_wait_s=" in busy, summaries
    assert 1 <= int(busy.split()[1]) <= 40, f"its window is 0.5 s, not the other topic's wait: {busy}"


def test_choosing_qos_for_a_topic_leaves_the_default_profile_alone(manager, peer):
    default = QoSPresetProfiles.SYSTEM_DEFAULT.value
    before = (default.reliability, default.durability, default.depth, default.history)
    peer.node.create_publisher(
        String,
        "/qos_source",
        QoSProfile(depth=5, reliability=BEST_EFFORT.reliability, durability=LATCHED.durability),
    )
    wait_for(lambda: manager.node.get_publishers_info_by_topic("/qos_source"), "publisher discovery")

    try:
        chosen = manager.get_qos_profile_for_topic(manager.node, "/qos_source")
        after = (default.reliability, default.durability, default.depth, default.history)
    finally:
        default.reliability, default.durability = before[0], before[1]

    assert (chosen.reliability, chosen.durability) == (BEST_EFFORT.reliability, LATCHED.durability)
    assert after == before


@pytest.mark.parametrize("bad", [-1.0, float("nan"), float("inf"), True])
def test_a_duration_that_would_never_end_is_refused(manager, bad):
    topic = "/parameter_events"  # every node has it
    one = within(8.0, lambda: manager.subscribe_topic(topic, duration=bad))
    several = within(
        8.0, lambda: ExtendedROS2Manager(manager).subscribe_multiple_topics([{"name": topic, "duration": bad}])
    )
    assert "finite number" in one.get("error", ""), one
    assert "finite number" in several[topic].get("error", ""), several
