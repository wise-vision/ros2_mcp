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
"""Stopping a timed publish, checked on a real ROS 2 node with a real subscriber.

tests/timed_publish_test.py replaces the server's node with a mock, so ROS name
resolution and message delivery never run there. These tests use a real node and
count what a real subscriber receives:

- a stop sent under another name of the same topic (relative name vs the absolute
  name of a namespaced server) must stop the loop;
- the timed call that was stopped must still get a result, so its client is not left
  waiting for a reply that never comes;
- cancelling the request itself must still end as a cancellation;
- a frequency above the cap is refused before anything is published.
"""

import asyncio
import json
import time
from unittest.mock import patch

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from server import server as srv
import server.ros2_manager as _rm
import server.timed_publish as _tp
import server.tools_ros2 as _tools
from server.ros2_manager import ROS2Manager
from server.ros2_manager_extended import ExtendedROS2Manager

NAMESPACE = "/robot1"
MOVING = "moving"
STOP = "stop"
STRING = "std_msgs/msg/String"


class _NamespacedServiceNode(Node):
    """The server's node as it is when the server runs with ``--ros-args -r __ns:=/robot1``."""

    def __init__(self):
        super().__init__("mcp_service_lister", namespace=NAMESPACE)


class _Listener:
    """A real subscriber on its own executor; ``received`` is what was really on the topic."""

    def __init__(self, topic: str):
        self.node = rclpy.create_node("timed_publish_live_listener")
        self.received: list[str] = []
        self.node.create_subscription(String, topic, lambda m: self.received.append(m.data), 100)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

    async def pump(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0)
            await asyncio.sleep(0.005)

    def count(self, value: str) -> int:
        return self.received.count(value)

    def close(self) -> None:
        self.executor.remove_node(self.node)
        self.executor.shutdown()
        self.node.destroy_node()


@pytest.fixture
def ros():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _manager(node_cls=None) -> ROS2Manager:
    if node_cls is None:
        manager = ROS2Manager()
    else:
        with patch.object(_rm, "ServiceNode", node_cls):
            manager = ROS2Manager()
    manager._discovery_warmed_up = True  # no container warm-up wait in tests
    return manager


def _json(contents) -> dict:
    assert contents, "tool call returned no content"
    return json.loads(contents[0].text)


def _timed(topic: str, data: str = MOVING, frequency: float = 20.0, duration: float = 8.0) -> dict:
    return {"topic_name": topic, "message_type": STRING, "data": {"data": data},
            "frequency": frequency, "duration": duration}


def _single(topic: str, data: str = STOP) -> dict:
    return {"topic_name": topic, "message_type": STRING, "data": {"data": data}}


async def _result_of(task: asyncio.Task, what: str) -> dict:
    """The tool result of a call that was stopped by another call. It must arrive."""
    try:
        return _json(await asyncio.wait_for(task, timeout=2.0))
    except asyncio.CancelledError:
        pytest.fail(f"{what}: the call ended as cancelled, so its MCP client never gets a reply")
    except asyncio.TimeoutError:
        pytest.fail(f"{what}: the call was still running 2 s after it was stopped")


async def _assert_moving_then_silent(listener: _Listener, stop) -> None:
    """Messages flow, then ``stop()`` runs, then nothing of the old loop may arrive."""
    await listener.pump(2.0)
    assert listener.count(MOVING) >= 5, (
        f"only {listener.count(MOVING)} messages arrived in 2 s: the timed publish is not reaching the topic"
    )
    await stop()
    await listener.pump(0.3)  # messages already on the wire when the stop returned
    before = listener.count(MOVING)
    await listener.pump(1.0)
    after = listener.count(MOVING)
    assert after == before, (
        f"{after - before} more '{MOVING}' messages arrived in the second after the stop call returned"
    )


@pytest.mark.parametrize(
    "timed_name, stop_name",
    [("cmd_vel", f"{NAMESPACE}/cmd_vel"), (f"{NAMESPACE}/cmd_vel", "cmd_vel")],
    ids=["timed-relative_stop-absolute", "timed-absolute_stop-relative"],
)
def test_stop_under_another_name_of_the_same_topic_stops_the_loop(ros, timed_name, stop_name):
    manager = _manager(_NamespacedServiceNode)
    listener = _Listener(f"{NAMESPACE}/cmd_vel")

    async def scenario():
        timed = asyncio.create_task(srv.call_tool("ros2_topic_publish", _timed(timed_name)))

        async def stop():
            assert _json(await srv.call_tool("ros2_topic_publish", _single(stop_name)))["status"] == "published"

        await _assert_moving_then_silent(listener, stop)
        assert (await _result_of(timed, "timed publish stopped under another name"))["status"] == "stopped"

    try:
        with patch.object(_tools, "_ros_instance", manager):
            asyncio.run(scenario())
    finally:
        listener.close()


def test_cancel_active_publish_under_another_name_stops_the_loop(ros):
    manager = _manager(_NamespacedServiceNode)
    listener = _Listener(f"{NAMESPACE}/cmd_vel")

    async def scenario():
        timed = asyncio.create_task(srv.call_tool("ros2_topic_publish", _timed("cmd_vel")))

        async def stop():
            args = {**_single(f"{NAMESPACE}/cmd_vel"), "cancel_active_publish": True}
            assert _json(await srv.call_tool("ros2_topic_publish", args))["was_active"] is True

        await _assert_moving_then_silent(listener, stop)
        result = await _result_of(timed, "timed publish stopped by cancel_active_publish")
        assert result["status"] == "stopped"
        assert result["stopped_by"] == "cancel_active_publish"

    try:
        with patch.object(_tools, "_ros_instance", manager):
            asyncio.run(scenario())
    finally:
        listener.close()


def test_multi_topic_timed_publish_is_stopped_under_another_name(ros):
    manager = _manager(_NamespacedServiceNode)
    extended = ExtendedROS2Manager(base_manager=manager)
    listener = _Listener(f"{NAMESPACE}/cmd_vel")

    async def scenario():
        multi = asyncio.create_task(extended.publish_multiple_topics([_timed("cmd_vel")]))

        async def stop():
            result = await manager.publish_to_topic(f"{NAMESPACE}/cmd_vel", STRING, {"data": STOP})
            assert result["status"] == "published"

        await _assert_moving_then_silent(listener, stop)
        try:
            await asyncio.wait_for(multi, timeout=2.0)
        except asyncio.CancelledError:
            pytest.fail("the multi-topic call ended as cancelled, so its MCP client never gets a reply")
        except asyncio.TimeoutError:
            pytest.fail("the multi-topic call was still running 2 s after its only topic was stopped")

    try:
        asyncio.run(scenario())
    finally:
        listener.close()


def test_a_timed_publish_stopped_by_a_newer_publish_returns_a_result(ros):
    manager = _manager()
    topic = "/timed_publish_live/stopped_by_single"

    async def scenario():
        timed = asyncio.create_task(srv.call_tool("ros2_topic_publish", _timed(topic)))
        await asyncio.sleep(0.5)
        assert _json(await srv.call_tool("ros2_topic_publish", _single(topic)))["status"] == "published"
        return await _result_of(timed, "timed publish stopped by a single publish")

    with patch.object(_tools, "_ros_instance", manager):
        result = asyncio.run(scenario())
    assert result["status"] == "stopped"
    assert result["stopped_by"] == "newer_publish"
    assert result["published_count"] >= 1
    assert result["elapsed_sec"] < 4.0, "the stopped call reports the time it really ran, not its duration"
    assert {"data", "frequency", "duration"} <= set(result)


def test_a_timed_publish_replaced_by_another_timed_publish_returns_a_result(ros):
    manager = _manager()
    topic = "/timed_publish_live/replaced"
    listener = _Listener(topic)

    async def scenario():
        first = asyncio.create_task(srv.call_tool("ros2_topic_publish", _timed(topic, data="first")))
        await listener.pump(1.5)
        second = asyncio.create_task(srv.call_tool("ros2_topic_publish", _timed(topic, data="second")))
        result = await _result_of(first, "timed publish replaced by a newer timed publish")
        await listener.pump(0.3)
        firsts = listener.count("first")
        await listener.pump(1.5)
        assert listener.count("first") == firsts, "the replaced loop kept publishing"
        assert listener.count("second") >= 5, "the newer timed publish is not reaching the topic"
        assert manager.cancel_timed_publish(topic)["was_active"] is True
        await _result_of(second, "second timed publish stopped by cancel_timed_publish")
        return result

    try:
        with patch.object(_tools, "_ros_instance", manager):
            result = asyncio.run(scenario())
    finally:
        listener.close()
    assert result["status"] == "stopped"
    assert result["stopped_by"] == "newer_publish"


def test_cancelling_the_request_itself_still_ends_as_cancelled(ros):
    """An MCP ``notifications/cancelled`` cancels the request task. That must stay a
    cancellation (no result is sent for a cancelled request) and must stop the loop."""
    manager = _manager()
    topic = "/timed_publish_live/request_cancelled"
    listener = _Listener(topic)

    async def scenario():
        timed = asyncio.create_task(srv.call_tool("ros2_topic_publish", _timed(topic)))
        await listener.pump(2.0)
        assert listener.count(MOVING) >= 5
        timed.cancel()
        with pytest.raises(asyncio.CancelledError):
            await timed
        await listener.pump(0.3)
        before = listener.count(MOVING)
        await listener.pump(1.0)
        assert listener.count(MOVING) == before, "the loop kept publishing after its request was cancelled"
        assert manager.cancel_timed_publish(topic)["was_active"] is False

    try:
        with patch.object(_tools, "_ros_instance", manager):
            asyncio.run(scenario())
    finally:
        listener.close()


def test_frequency_above_the_cap_is_refused_before_publishing(ros):
    manager = _manager()
    topic = "/timed_publish_live/too_fast"
    listener = _Listener(topic)

    async def scenario():
        started = time.monotonic()
        result = _json(await srv.call_tool("ros2_topic_publish", _timed(topic, frequency=1_000_000.0, duration=2.0)))
        took = time.monotonic() - started
        await listener.pump(0.5)
        return result, took

    try:
        with patch.object(_tools, "_ros_instance", manager):
            result, took = asyncio.run(scenario())
    finally:
        listener.close()
    assert "frequency" in result.get("error", "").lower(), f"expected a frequency error, got {result}"
    assert took < 1.0, f"the refused call took {took:.2f} s"
    assert listener.received == [], "a refused timed publish must not publish anything"


def test_frequency_cap_boundary():
    assert getattr(_tp, "MAX_PUBLISH_FREQUENCY_HZ", None) == 1000.0
    assert _tp.validate_timed_publish_args(1000.0, 1.0) is None
    assert _tp.validate_timed_publish_args(1000.5, 1.0) is not None
