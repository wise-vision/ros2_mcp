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
"""A publish asks the server's own node for the subscribers' QoS; it creates no node.

Measured defect: ``publish_to_topic`` created a temporary ROS node
(``mcp_publish_tmp``) for every call, only to read the QoS of the topic's
subscribers, and destroyed it again. Creating and destroying a node took 8 to
58 ms per publish on the event loop (Jazzy, Fast DDS, loaded host), against
0.1 to 0.4 ms for the same question put to the server's long-lived node, and
both gave the same answer in 400 of 400 comparisons. Every publish paid it,
a stop message included.

What these tests pin down, all on a real node:

- no node is created by a single publish or by a timed publish;
- the publisher still takes its QoS from the topic's subscribers: reliable and
  transient-local when a subscriber asks for that, best-effort and volatile
  when every subscriber is, and the message arrives in both cases;
- a subscriber in another process is seen as well.

The QoS tests pass before and after the change: they are the guard against
"fixing" the first one by dropping the lookup.

Every test waits (bounded) until the server's node has discovered the
subscriber before it publishes. With Fast DDS a subscriber in the same
process is visible at once, but other RMW implementations may report it a
moment later; without the wait the lookup could answer "no subscribers" and
the test would fail for a reason that is not the code under test.
"""

import asyncio
import contextlib
import subprocess
import sys
import time
from unittest.mock import patch

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

from server.ros2_manager import ROS2Manager

STRING = "std_msgs/msg/String"

RELIABLE_LATCHED = QoSProfile(
    depth=5, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
)
BEST_EFFORT_VOLATILE = QoSProfile(
    depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.VOLATILE
)


@pytest.fixture
def ros():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _real_manager() -> ROS2Manager:
    manager = ROS2Manager()
    manager._discovery_warmed_up = True
    return manager


def _wait_until_discovered(manager: ROS2Manager, topic: str, timeout: float = 15.0) -> None:
    """Block until the server's node sees a subscriber on ``topic`` (bounded)."""
    deadline = time.monotonic() + timeout
    while not manager.node.get_subscriptions_info_by_topic(topic):
        assert time.monotonic() < deadline, f"the server's node never discovered the subscriber on {topic}"
        time.sleep(0.02)


class _Listener:
    def __init__(self, topic: str, qos: QoSProfile):
        self.node = rclpy.create_node("publish_qos_lookup_listener")
        self.received: list = []
        self.node.create_subscription(String, topic, lambda m: self.received.append(m.data), qos)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

    async def pump(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0)
            await asyncio.sleep(0.005)

    def close(self) -> None:
        self.executor.remove_node(self.node)
        self.executor.shutdown()
        self.node.destroy_node()


@contextlib.contextmanager
def _recorded_node_creations():
    """Names of every rclpy node constructed inside the block, however it is constructed."""
    created: list = []
    original = Node.__init__

    def recording_init(self, node_name, *args, **kwargs):
        created.append(node_name)
        original(self, node_name, *args, **kwargs)

    with patch.object(Node, "__init__", recording_init):
        yield created


@contextlib.contextmanager
def _recorded_publisher_qos(manager: ROS2Manager):
    """The QoS profile of every publisher the server's node creates inside the block."""
    seen: list = []
    real = manager.node.create_publisher

    def spy(msg_type, topic, qos_profile, *args, **kwargs):
        seen.append(qos_profile)
        return real(msg_type, topic, qos_profile, *args, **kwargs)

    with patch.object(manager.node, "create_publisher", spy):
        yield seen


# ---------------------------------------------------------------------------
# no node per publish
# ---------------------------------------------------------------------------


def test_the_recorder_sees_a_node_being_created(ros):
    """The instrument itself: a node created inside the block is recorded."""
    with _recorded_node_creations() as created:
        node = rclpy.create_node("publish_qos_lookup_probe")
        node.destroy_node()
    assert created == ["publish_qos_lookup_probe"]


def test_a_single_publish_creates_no_node(ros):
    manager = _real_manager()
    topic = "/publish_qos_lookup_test/no_node_single"
    listener = _Listener(topic, RELIABLE_LATCHED)
    _wait_until_discovered(manager, topic)

    async def scenario():
        with _recorded_node_creations() as created:
            result = await manager.publish_to_topic(topic, STRING, {"data": "one"})
        await listener.pump(0.5)
        return result, created

    try:
        result, created = asyncio.run(scenario())
    finally:
        listener.close()

    assert result["status"] == "published", result
    assert listener.received == ["one"]
    assert created == [], f"a publish created these nodes: {created}"


def test_a_timed_publish_creates_no_node(ros):
    manager = _real_manager()
    topic = "/publish_qos_lookup_test/no_node_timed"
    listener = _Listener(topic, RELIABLE_LATCHED)
    _wait_until_discovered(manager, topic)

    async def scenario():
        pump = asyncio.create_task(listener.pump(1.0))
        with _recorded_node_creations() as created:
            result = await manager.publish_to_topic(topic, STRING, {"data": "tick"}, frequency=20.0, duration=0.2)
        await pump
        return result, created

    try:
        result, created = asyncio.run(scenario())
    finally:
        listener.close()

    assert result["status"] == "published", result
    assert result["published_count"] >= 1
    assert listener.received and set(listener.received) == {"tick"}
    assert created == [], f"a timed publish created these nodes: {created}"


# ---------------------------------------------------------------------------
# the lookup itself is kept (these pass before and after the change)
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "subscriber_qos, reliability, durability",
    [
        (RELIABLE_LATCHED, QoSReliabilityPolicy.RELIABLE, QoSDurabilityPolicy.TRANSIENT_LOCAL),
        (BEST_EFFORT_VOLATILE, QoSReliabilityPolicy.BEST_EFFORT, QoSDurabilityPolicy.VOLATILE),
    ],
    ids=["reliable_transient_local", "best_effort_volatile"],
)
def test_the_publisher_takes_its_qos_from_the_subscriber(ros, subscriber_qos, reliability, durability):
    manager = _real_manager()
    topic = f"/publish_qos_lookup_test/adopts_{reliability.name.lower()}"
    listener = _Listener(topic, subscriber_qos)
    _wait_until_discovered(manager, topic)

    async def scenario():
        with _recorded_publisher_qos(manager) as seen:
            result = await manager.publish_to_topic(topic, STRING, {"data": "hello"})
        await listener.pump(0.5)
        return result, seen

    try:
        result, seen = asyncio.run(scenario())
    finally:
        listener.close()

    assert result["status"] == "published", result
    assert len(seen) == 1, f"expected one publisher, got {len(seen)}"
    assert seen[0].reliability == reliability
    assert seen[0].durability == durability
    assert listener.received == ["hello"]


_OTHER_PROCESS_SUBSCRIBER = r"""
import sys
import rclpy
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node("publish_qos_lookup_remote")
node.create_subscription(String, sys.argv[1], lambda m: print("got " + m.data, flush=True), QoSProfile(
    depth=5, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
print("ready", flush=True)
rclpy.spin(node)
"""


def test_a_subscriber_in_another_process_decides_the_qos(ros):
    manager = _real_manager()
    topic = "/publish_qos_lookup_test/remote"
    child = subprocess.Popen(
        [sys.executable, "-c", _OTHER_PROCESS_SUBSCRIBER, topic], stdout=subprocess.PIPE, text=True
    )
    try:
        assert child.stdout.readline().strip() == "ready"
        _wait_until_discovered(manager, topic)

        async def scenario():
            with _recorded_publisher_qos(manager) as seen:
                result = await manager.publish_to_topic(topic, STRING, {"data": "over-the-wire"})
            return result, seen

        result, seen = asyncio.run(scenario())
        assert result["status"] == "published", result
        assert result["acknowledged"] is True, result
        assert len(seen) == 1
        assert seen[0].reliability == QoSReliabilityPolicy.RELIABLE
        assert seen[0].durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
        assert child.stdout.readline().strip() == "got over-the-wire"
    finally:
        child.kill()
        child.wait(timeout=10)
