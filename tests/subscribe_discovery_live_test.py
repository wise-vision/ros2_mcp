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

import subprocess
import sys
import threading
import time
from unittest.mock import patch

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.subscription import Subscription
from std_msgs.msg import String

from server import ros2_manager, tools_ros2_extended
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
        self.timers: list[threading.Timer] = []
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
            self.timers.append(threading.Timer(delay, start))
            self.timers[-1].start()
        else:
            start()

    def close(self):
        for timer in self.timers:
            timer.cancel()
            timer.join()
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


@pytest.fixture
def reliable_default(monkeypatch):
    """What SYSTEM_DEFAULT means for a subscription under Cyclone DDS. Fast DDS makes it best effort, which would
    connect to a best-effort publisher by luck."""
    monkeypatch.setattr(ros2_manager, "_fresh_default_qos", lambda: QoSProfile(depth=10))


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
def test_a_late_best_effort_publisher_is_heard(ros, reliable_default, subscribe):
    """Cameras and lidars publish best effort; a reliable subscription never connects to them."""
    manager, peer = ros
    peer.list_topic("/late_sensor")
    _listed(manager, "/late_sensor")
    peer.publish("/late_sensor", qos=BEST_EFFORT, delay=1.0)
    assert subscribe(manager, "/late_sensor", duration=0.5)["count"] >= 1


LATCHED_NODE = """
import sys
import rclpy
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node("late_map_server")
qos = QoSProfile(
    depth=5, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
)
pub = node.create_publisher(String, sys.argv[1], qos)
pub.publish(String(data="only one"))
rclpy.spin(node)
"""


def _latched_node(topic, delay):
    """A map server that comes up later, in a process of its own like a real one. It publishes once, before anyone
    has discovered it, so only a transient-local subscription still gets the message. Returns a function that ends it."""
    late = []

    def start():
        late.append(subprocess.Popen([sys.executable, "-c", LATCHED_NODE, topic], stderr=subprocess.DEVNULL))

    timer = threading.Timer(delay, start)
    timer.start()

    def close():
        timer.cancel()
        timer.join()
        for process in late:
            process.kill()
            process.wait()

    return close


@both
def test_the_latched_message_of_a_node_that_starts_late_is_delivered(ros, subscribe):
    manager, peer = ros
    peer.list_topic("/late_map")
    _listed(manager, "/late_map")
    close = _latched_node("/late_map", 1.0)
    try:
        assert subscribe(manager, "/late_map", duration=1.0)["count"] == 1
    finally:
        close()


@both
@pytest.mark.parametrize("wait", ["5", "0"], ids=["during the wait", "in the window"])
def test_a_late_latched_publisher_gets_a_latched_subscription(ros, reliable_default, subscribe, wait, monkeypatch):
    """Seen from another node, because delivery alone proves nothing: Fast DDS often hands an old message to a
    volatile subscription too. The publisher stays silent, so no message can end the call early."""
    manager, peer = ros
    monkeypatch.setenv(WAIT_ENV, wait)
    peer.list_topic("/late_latched")
    _listed(manager, "/late_latched")
    timer = threading.Timer(0.8, lambda: peer.node.create_publisher(String, "/late_latched", LATCHED))
    peer.timers.append(timer)
    call = threading.Thread(target=lambda: subscribe(manager, "/late_latched", duration=3.0), daemon=True)
    seen = set()
    call.start()
    timer.start()
    while call.is_alive():
        infos = peer.node.get_subscriptions_info_by_topic("/late_latched")
        seen |= {i.qos_profile.durability for i in infos}
        time.sleep(0.02)
    assert QoSDurabilityPolicy.TRANSIENT_LOCAL in seen, seen


@both
@pytest.mark.parametrize("wait", ["0", "0.3"], ids=["wait off", "wait over"])
def test_a_publisher_that_appears_in_the_window_is_heard(ros, reliable_default, subscribe, wait, monkeypatch):
    """The wait is over, or switched off, but the caller is still listening: QoS must still follow the publisher."""
    manager, peer = ros
    monkeypatch.setenv(WAIT_ENV, wait)
    for topic in ("/window_map", "/window_sensor"):
        peer.list_topic(topic)
        _listed(manager, topic)
    close = _latched_node("/window_map", 0.8)
    try:
        # Fast DDS now and then needs 3 s to announce a new node; the message limit ends the call early.
        assert subscribe(manager, "/window_map", duration=12.0, message_limit=1)["count"] == 1
    finally:
        close()
    peer.publish("/window_sensor", qos=BEST_EFFORT, delay=0.8)
    assert subscribe(manager, "/window_sensor", duration=12.0, message_limit=1)["count"] == 1


def test_the_multi_topic_tool_reports_the_wait_per_topic(ros):
    manager, peer = ros
    peer.publish("/tool_live", period=0.05)
    peer.list_topic("/tool_empty")
    _listed(manager, "/tool_live", publishers=1)
    _listed(manager, "/tool_empty")
    with patch.object(tools_ros2_extended, "get_ros_extended", lambda: ExtendedROS2Manager(manager)):
        content = tools_ros2_extended.SubscribeMultipleTopicsTool().run_tool(
            {"topics": [{"name": "/tool_live", "duration": 0.3}, {"name": "/tool_empty", "duration": 0.3}]}
        )
    summaries = [c.text for c in content if "messages received" in getattr(c, "text", "")]
    assert len(summaries) == 2 and all("discovery_wait_s=" in t for t in summaries), summaries
    assert any("[/tool_empty] 0 messages" in t and "publisher_count=0" in t for t in summaries), summaries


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


@both
def test_a_publisher_found_in_the_window_is_counted(ros, subscribe, monkeypatch):
    """The reply must not say "publisher_count=0" next to the message that this publisher sent."""
    manager, peer = ros
    monkeypatch.setenv(WAIT_ENV, "0")
    peer.list_topic("/window_count")
    _listed(manager, "/window_count")
    peer.publish("/window_count", delay=0.8)
    result = subscribe(manager, "/window_count", duration=12.0, message_limit=1)
    assert (result["count"], result["publisher_count"]) == (1, 1)


@both
def test_a_failing_graph_query_does_not_hold_up_a_connected_subscription(ros, subscribe, monkeypatch):
    manager, peer = ros
    if not hasattr(Subscription, "get_publisher_count"):
        pytest.skip("this distro only has the graph query")
    peer.node.create_publisher(String, "/no_graph", 10)
    _listed(manager, "/no_graph", publishers=1)

    def unavailable(self, topic):
        raise RuntimeError("graph unavailable")

    monkeypatch.setattr(rclpy.node.Node, "count_publishers", unavailable)
    result = subscribe(manager, "/no_graph", duration=0.2)
    assert result["publisher_count"] == 1
    assert result["discovery_wait_s"] < 1.0
