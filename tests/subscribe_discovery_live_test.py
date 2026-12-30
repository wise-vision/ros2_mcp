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
"""A new subscription must really be connected before its receive window counts (follow-up to #71 / #89).

All cases use real nodes. ``no_match_count`` removes ``Subscription.get_publisher_count``, which ROS 2 Humble does
not have: there the server only sees that a publisher EXISTS, not that the new subscription is connected to it.
"""

import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.subscription import Subscription
from std_msgs.msg import String

from server.ros2_manager import ROS2Manager
from server.ros2_manager_extended import ExtendedROS2Manager

WAIT_ENV = "MCP_ROS_SUBSCRIBE_DISCOVERY_SEC"
BEST_EFFORT = QoSProfile(depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT)
LATCHED = QoSProfile(
    depth=5, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
)


class Peer:
    """Another ROS participant, spinning in its own thread."""

    def __init__(self):
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("discovery_peer", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        while not self.stop.is_set():
            self.executor.spin_once(timeout_sec=0.02)

    def list_topic(self, topic):
        """Make the topic visible without publishing on it."""
        self.node.create_subscription(String, topic, lambda _m: None, 10)

    def publish(self, topic, qos=10, period=0.1, delay=0.0, once=False):
        def start():
            pub = self.node.create_publisher(String, topic, qos)
            if once:
                pub.publish(String(data="only one"))
            else:
                self.node.create_timer(period, lambda: pub.publish(String(data="tick")))

        if delay:
            threading.Timer(delay, start).start()
        else:
            start()

    def close(self):
        self.stop.set()
        self.thread.join(3)
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


@pytest.fixture
def ros(monkeypatch):
    monkeypatch.delenv(WAIT_ENV, raising=False)
    monkeypatch.delenv("MCP_ROS_DISCOVERY_TIMEOUT_SEC", raising=False)
    if not rclpy.ok():
        rclpy.init()
    manager = ROS2Manager()
    manager._discovery_warmed_up = True
    peer = Peer()
    yield manager, peer
    peer.close()
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def no_match_count(monkeypatch):
    for cls in Subscription.__mro__:  # Lyrical inherits it from a base class
        if "get_publisher_count" in vars(cls):
            monkeypatch.delattr(cls, "get_publisher_count")
    assert not hasattr(Subscription, "get_publisher_count")


def _listed(manager, topic, publishers=0):
    end = time.monotonic() + 15
    while time.monotonic() < end:
        names = {n for n, _ in manager.node.get_topic_names_and_types()}
        if topic in names and manager.node.count_publishers(topic) >= publishers:
            return
        time.sleep(0.02)
    raise AssertionError(f"{topic} never showed up")


def _single(manager, topic, **kw):
    return manager.subscribe_topic(topic, **kw)


def _multi(manager, topic, **kw):
    return ExtendedROS2Manager(manager).subscribe_multiple_topics([{"name": topic, **kw}])[topic]


both = pytest.mark.parametrize("subscribe", [_single, _multi], ids=["single", "multiple"])


@both
def test_a_late_publisher_is_heard_and_the_wait_is_reported(ros, subscribe):
    manager, peer = ros
    peer.list_topic("/late")
    _listed(manager, "/late")
    peer.publish("/late", delay=1.0)
    result = subscribe(manager, "/late", duration=0.5)
    assert result["count"] >= 1
    assert result["publisher_count"] >= 1
    assert 0.5 <= result["discovery_wait_s"] <= 4.5


@both
def test_a_late_best_effort_publisher_is_heard(ros, subscribe):
    """Cameras and lidars publish best effort; a reliable subscription never connects to them."""
    manager, peer = ros
    peer.list_topic("/late_sensor")
    _listed(manager, "/late_sensor")
    peer.publish("/late_sensor", qos=BEST_EFFORT, delay=1.0)
    assert subscribe(manager, "/late_sensor", duration=0.5)["count"] >= 1


@both
def test_the_latched_message_of_a_node_that_starts_late_is_delivered(ros, subscribe):
    """A map server that comes up during the wait. It publishes once, before anyone has discovered it, so only a
    transient-local subscription still gets the message."""
    manager, peer = ros
    peer.list_topic("/late_map")
    _listed(manager, "/late_map")
    late = []

    def start():
        late.append(Peer())
        late[0].publish("/late_map", qos=LATCHED, once=True)

    timer = threading.Timer(1.0, start)
    timer.start()
    try:
        assert subscribe(manager, "/late_map", duration=1.0)["count"] == 1
    finally:
        timer.join()
        late[0].close()


@both
def test_without_a_match_count_a_visible_publisher_is_still_given_time(ros, no_match_count, subscribe):
    """Humble: the publisher is visible at once, so waiting for visibility alone waits for nothing."""
    manager, peer = ros
    peer.publish("/slow_ticks", period=0.4)
    _listed(manager, "/slow_ticks", publishers=1)
    result = subscribe(manager, "/slow_ticks", duration=0.02, message_limit=1)
    assert result["count"] == 1


@both
def test_a_silent_publisher_costs_only_a_short_extra_wait_without_a_match_count(ros, no_match_count, subscribe):
    manager, peer = ros
    peer.node.create_publisher(String, "/silent", 10)
    _listed(manager, "/silent", publishers=1)
    start = time.monotonic()
    result = subscribe(manager, "/silent", duration=0.2)
    assert result["count"] == 0
    assert time.monotonic() - start < 2.5


@both
def test_the_subscribe_wait_has_its_own_setting(ros, subscribe, monkeypatch):
    """Turning it off must not need MCP_ROS_DISCOVERY_TIMEOUT_SEC=0, which also turns off the start-up warm-up."""
    manager, peer = ros
    peer.list_topic("/nobody")
    _listed(manager, "/nobody")
    monkeypatch.setenv(WAIT_ENV, "0")
    start = time.monotonic()
    result = subscribe(manager, "/nobody", duration=0.3)
    assert time.monotonic() - start < 1.5
    assert (result["count"], result["publisher_count"]) == (0, 0)

    monkeypatch.setenv(WAIT_ENV, "1.0")
    monkeypatch.setenv("MCP_ROS_DISCOVERY_TIMEOUT_SEC", "30")
    start = time.monotonic()
    subscribe(manager, "/nobody", duration=0.3)
    assert 1.0 <= time.monotonic() - start < 3.0


def test_a_topic_nobody_publishes_does_not_eat_the_window_of_the_others(ros):
    manager, peer = ros
    peer.list_topic("/empty")
    peer.publish("/busy", period=0.05)
    _listed(manager, "/empty")
    _listed(manager, "/busy", publishers=1)
    start = time.monotonic()
    result = ExtendedROS2Manager(manager).subscribe_multiple_topics(
        [{"name": "/empty", "duration": 0.5}, {"name": "/busy", "duration": 0.5}]
    )
    assert time.monotonic() - start < 7.0
    assert result["empty" if "empty" in result else "/empty"]["count"] == 0
    assert 5 <= result["/busy"]["count"] <= 25, "its window is 0.5 s, not the other topic's wait"


@both
def test_a_connected_publisher_adds_no_noticeable_wait(ros, subscribe):
    manager, peer = ros
    peer.publish("/live", period=0.05)
    _listed(manager, "/live", publishers=1)
    result = subscribe(manager, "/live", duration=0.5)
    assert result["count"] >= 5
    assert result["discovery_wait_s"] < 1.0
