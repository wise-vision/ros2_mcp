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
"""A single publish must not lose its message.

Measured defect: ``publish_to_topic`` created a publisher, published once and
destroyed the publisher at once. As the first stop after a fresh server start,
a zero-velocity "stop" was not delivered in 2 of 40 starts, although the tool
answered ``status: "published"``. The publisher is now kept alive until every
matched reliable subscription acknowledged the message, for at most
``PUBLISH_ACK_TIMEOUT_SEC``, and the result says whether that happened
(``acknowledged``).

What these tests pin down:

- order: publish, then the ack wait, then destroy_publisher;
- the wait never blocks the event loop (the point of #77): a ticker keeps
  running and a second call on another topic is served while one call waits;
- an ack that never comes ends the call after the time limit with
  ``acknowledged: false`` and a warning, and the publisher is destroyed;
- cancelling the request during the wait ends as ``CancelledError`` and the
  publisher is destroyed;
- the #77 ordering is unchanged: the stop message is already published when
  the wait starts, and a timed loop's own publisher is never waited on;
- on a real node: an unacknowledged sample makes ``wait_for_all_acked`` with
  a zero timeout return False at once (the polling relies on this), a single
  publish with a real subscriber is acknowledged and received, and with no
  subscriber it returns promptly.

Every wait is bounded, so on the unfixed code (or a mutant that waits
forever) these tests FAIL rather than hang.
"""

import asyncio
import json
import math
import os
import signal
import subprocess
import sys
import time
from unittest.mock import MagicMock, patch

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

from server import server as srv
import server.ros2_manager as _rm
import server.tools_ros2 as _tools
from server.ros2_manager import ROS2Manager

STRING = "std_msgs/msg/String"


def _ensure_rclpy():
    if not rclpy.ok():
        rclpy.init()


@pytest.fixture
def ros():
    _ensure_rclpy()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _new_manager(mock_node_cls) -> ROS2Manager:
    mock_node = MagicMock()
    mock_node.resolve_topic_name.side_effect = lambda name: name if name.startswith("/") else f"/{name}"
    mock_node_cls.return_value = mock_node
    manager = ROS2Manager()
    manager._discovery_warmed_up = True  # no container warm-up wait in tests
    return manager


def _json(contents) -> dict:
    assert contents, "tool call returned no content"
    return json.loads(contents[0].text)


def _single(topic: str, data: str = "stop") -> dict:
    return {"topic_name": topic, "message_type": STRING, "data": {"data": data}}


class _FakeAckPublisher(MagicMock):
    """A publisher whose acknowledgment arrives ``ack_after`` seconds after ``publish``.

    ``wait_for_all_acked(timeout)`` behaves like the real call: with a zero
    timeout it answers at once, with a positive timeout it blocks the calling
    thread until acknowledged or until the timeout is over. ``ack_after=inf``
    means the acknowledgment never comes.
    """

    def configure(self, events: list, name: str, ack_after: float):
        self._events = events
        self._name = name
        self._ack_after = ack_after
        self._ready_at = None
        self.publish.side_effect = self._publish
        self.wait_for_all_acked.side_effect = self._wait
        return self

    def _publish(self, msg):
        self._events.append((self._name, "publish"))
        self._ready_at = time.monotonic() + self._ack_after

    def _acked(self) -> bool:
        return self._ready_at is not None and time.monotonic() >= self._ready_at

    def _wait(self, timeout=None):
        self._events.append((self._name, "wait"))
        seconds = timeout.nanoseconds / 1e9 if timeout is not None else math.inf
        if not self._acked() and seconds > 0:
            end = time.monotonic() + seconds
            while not self._acked() and time.monotonic() < end:
                time.sleep(0.001)
        return self._acked()


def _wire(manager: ROS2Manager, events: list, acks: dict) -> dict:
    """create_publisher hands out a fake publisher per topic; destroy is recorded."""
    pubs = {}

    def create_publisher(msg_class, topic, qos):
        # The first publisher of a topic is named after the topic, a later one
        # "<topic>#2", so a timed loop's publisher and a stop call's publisher
        # on the same topic can be told apart in `events`.
        base = topic.lstrip("/")
        name = base
        while name in pubs:
            name = f"{base}#{int(name.partition('#')[2] or 1) + 1}"
        pubs[name] = _FakeAckPublisher().configure(events, name, acks.get(base, 0.0))
        return pubs[name]

    def destroy_publisher(pub):
        events.append((pub._name, "destroy"))

    manager.node.create_publisher.side_effect = create_publisher
    manager.node.destroy_publisher.side_effect = destroy_publisher
    return pubs


def _first(events: list, name: str, what: str) -> int:
    return events.index((name, what))


async def _until(condition, what: str, timeout: float = 3.0) -> None:
    """Wait for ``condition()``; fail the test instead of hanging when it never holds."""
    end = time.monotonic() + timeout
    while not condition():
        if time.monotonic() > end:
            pytest.fail(f"never happened within {timeout:g}s: {what}")
        await asyncio.sleep(0.005)


# --------------------------------------------------------------------------
# mocked node: order, event loop, timeout, cancellation
# --------------------------------------------------------------------------


def test_the_ack_limit_is_five_seconds_and_defined_once():
    import server.timed_publish as _tp

    assert _tp.PUBLISH_ACK_TIMEOUT_SEC == 5.0
    assert _rm.PUBLISH_ACK_TIMEOUT_SEC is _tp.PUBLISH_ACK_TIMEOUT_SEC


@patch.object(_rm, "ServiceNode")
def test_ack_wait_happens_after_publish_and_before_destroy(mock_node_cls, ros):
    manager = _new_manager(mock_node_cls)
    events: list = []
    _wire(manager, events, {"stop": 0.05})

    result = asyncio.run(manager.publish_to_topic("/stop", STRING, {"data": "stop"}))

    assert result["status"] == "published"
    assert result["acknowledged"] is True
    assert "warning" not in result
    assert result["data"] == {"data": "stop"}
    publish, first_wait, destroy = (
        _first(events, "stop", "publish"),
        _first(events, "stop", "wait"),
        _first(events, "stop", "destroy"),
    )
    assert publish < first_wait < destroy, events
    # The publisher is destroyed once, and only after the last wait.
    assert events.count(("stop", "destroy")) == 1
    assert events[-1] == ("stop", "destroy"), events
    assert events.count(("stop", "publish")) == 1, "the message must be published exactly once"


@patch.object(_rm, "ServiceNode")
def test_ack_wait_does_not_block_the_event_loop(mock_node_cls, ros):
    """A call waiting 0.5 s for its ack leaves the loop free: a ticker advances
    and a second call on another topic is served in well under 0.2 s."""
    manager = _new_manager(mock_node_cls)
    events: list = []
    _wire(manager, events, {"slow_stop": 0.5, "other": 0.0})

    async def scenario():
        ticks = {"n": 0}

        async def ticker():
            while True:
                await asyncio.sleep(0.02)
                ticks["n"] += 1

        ticker_task = asyncio.create_task(ticker())
        slow = asyncio.create_task(manager.publish_to_topic("/slow_stop", STRING, {"data": "stop"}))
        # the slow call is now inside its ack wait
        await _until(lambda: ("slow_stop", "wait") in events, "the call started its ack wait")
        ticks_before = ticks["n"]
        t0 = time.monotonic()
        with patch.object(_tools, "_ros_instance", manager):
            other = _json(await srv.call_tool("ros2_topic_publish", _single("/other")))
        other_seconds = time.monotonic() - t0
        slow_done_when_other_returned = slow.done()
        slow_result = await asyncio.wait_for(slow, timeout=3.0)
        ticks_during = ticks["n"] - ticks_before
        ticker_task.cancel()
        return other, other_seconds, slow_done_when_other_returned, slow_result, ticks_during

    other, other_seconds, slow_done, slow_result, ticks_during = asyncio.run(scenario())

    assert ticks_during >= 10, f"the event loop ran only {ticks_during} ticker steps while a call waited 0.5 s for its ack"
    assert other_seconds < 0.2, f"a second call was served only after {other_seconds:.2f}s during the ack wait"
    assert slow_done is False, "the second call returned only after the first one finished: the wait blocked the loop"
    assert other["status"] == "published" and other["acknowledged"] is True
    assert slow_result["status"] == "published" and slow_result["acknowledged"] is True


@patch.object(_rm, "ServiceNode")
def test_missing_ack_ends_after_the_limit_with_a_warning(mock_node_cls, ros):
    manager = _new_manager(mock_node_cls)
    events: list = []
    _wire(manager, events, {"stop": math.inf})

    async def scenario():
        t0 = time.monotonic()
        # Bounded here, so a wait that ignores the limit fails instead of hanging.
        result = await asyncio.wait_for(
            manager.publish_to_topic("/stop", STRING, {"data": "stop"}), timeout=4.0
        )
        return result, time.monotonic() - t0

    with patch.object(_rm, "PUBLISH_ACK_TIMEOUT_SEC", 0.3, create=True):
        result, seconds = asyncio.run(scenario())

    assert result["status"] == "published"
    assert result["acknowledged"] is False
    assert isinstance(result["warning"], str) and "acknowledge" in result["warning"]
    assert 0.25 <= seconds < 1.5, f"the call ended after {seconds:.2f}s, the limit was 0.3 s"
    assert events[-1] == ("stop", "destroy"), events
    assert events.count(("stop", "destroy")) == 1


@patch.object(_rm, "ServiceNode")
def test_cancelling_the_request_during_the_wait_destroys_the_publisher(mock_node_cls, ros):
    manager = _new_manager(mock_node_cls)
    events: list = []
    _wire(manager, events, {"stop": math.inf})

    async def scenario():
        task = asyncio.create_task(manager.publish_to_topic("/stop", STRING, {"data": "stop"}))
        await _until(lambda: ("stop", "wait") in events, "the call started its ack wait")
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(task, timeout=3.0)
        assert task.cancelled()

    with patch.object(_rm, "PUBLISH_ACK_TIMEOUT_SEC", 10.0, create=True):
        t0 = time.monotonic()
        asyncio.run(scenario())
        assert time.monotonic() - t0 < 3.0, "cancelling did not end the wait"

    assert events.count(("stop", "destroy")) == 1, events
    assert events[-1] == ("stop", "destroy"), events
    waits_after_destroy = [e for e in events[events.index(("stop", "destroy")):] if e == ("stop", "wait")]
    assert not waits_after_destroy, "the publisher was used after it was destroyed"


@patch.object(_rm, "ServiceNode")
def test_stop_message_is_published_before_the_wait_starts(mock_node_cls, ros):
    """#77 ordering stays: the timed loop is stopped and the stop message is
    published before the stop call's ack wait starts, nothing of the timed
    loop follows it, and the timed loop's own publisher is never waited on."""
    manager = _new_manager(mock_node_cls)
    events: list = []
    _wire(manager, events, {"cmd_vel": 0.3})
    timed_pub, stop_pub = "cmd_vel", "cmd_vel#2"

    async def scenario():
        timed = asyncio.create_task(
            manager.publish_to_topic("/cmd_vel", STRING, {"data": "go"}, frequency=50.0, duration=30.0)
        )
        await _until(lambda: events.count((timed_pub, "publish")) >= 3, "the timed loop published")
        stop = asyncio.create_task(manager.publish_to_topic("/cmd_vel", STRING, {"data": "stop"}))
        stopped = await asyncio.wait_for(timed, timeout=3.0)
        stop_result = await asyncio.wait_for(stop, timeout=3.0)
        return stopped, stop_result

    stopped, stop_result = asyncio.run(scenario())

    assert stopped["status"] == "stopped" and stopped["stopped_by"] == "newer_publish"
    assert "acknowledged" not in stopped, "a timed publish does not report an acknowledgment"
    assert stop_result["status"] == "published" and stop_result["acknowledged"] is True

    assert (timed_pub, "wait") not in events, "the timed loop's publisher must not be waited on"
    stop_published = _first(events, stop_pub, "publish")
    stop_waited = _first(events, stop_pub, "wait")
    assert stop_published < stop_waited, "the ack wait started before the stop message was published"
    assert (timed_pub, "publish") not in events[stop_published:], (
        "the timed loop published after the stop message: the stop was not the last message"
    )
    assert events.count((stop_pub, "publish")) == 1


@patch.object(_rm, "ServiceNode")
def test_a_failing_ack_check_does_not_turn_a_published_message_into_an_error(mock_node_cls, ros):
    """The message is already out; a broken ack check is reported as not acknowledged."""
    manager = _new_manager(mock_node_cls)
    events: list = []
    pub = _FakeAckPublisher().configure(events, "stop", 0.0)
    pub.wait_for_all_acked.side_effect = RuntimeError("publisher invalid")
    manager.node.create_publisher.return_value = pub
    manager.node.destroy_publisher.side_effect = lambda p: events.append(("stop", "destroy"))

    result = asyncio.run(manager.publish_to_topic("/stop", STRING, {"data": "stop"}))

    assert result["status"] == "published"
    assert result["acknowledged"] is False
    assert "warning" in result
    assert ("stop", "destroy") in events


# --------------------------------------------------------------------------
# real node: zero-timeout semantics, real subscriber, no subscriber
# --------------------------------------------------------------------------

_STOPPABLE_SUBSCRIBER = """
import sys
import rclpy
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node("publish_ack_stoppable_sub")
node.create_subscription(String, sys.argv[1], lambda m: None, 10)
while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)
"""


def test_zero_timeout_returns_at_once_while_a_sample_is_unacknowledged(ros):
    """The polling in publish_to_topic relies on this: with a reliable
    subscriber that cannot acknowledge (its process is stopped), a zero
    timeout answers False immediately instead of waiting; a positive timeout
    waits for the time given; once the subscriber runs again it answers True."""
    from rclpy.duration import Duration

    node = rclpy.create_node("publish_ack_zero_timeout_pub")
    qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)
    # Its own topic: a helper of another test that is still leaving the graph must not be counted here.
    topic = "/publish_ack_test/zero_timeout_reader"
    pub = node.create_publisher(String, topic, qos)
    child = subprocess.Popen([sys.executable, "-c", _STOPPABLE_SUBSCRIBER, topic])
    try:
        deadline = time.monotonic() + 15.0
        while pub.get_subscription_count() < 1 and time.monotonic() < deadline:
            time.sleep(0.05)
        assert pub.get_subscription_count() == 1, "the helper subscriber did not match"
        assert pub.wait_for_all_acked(Duration(seconds=0)) is True  # nothing published yet

        os.kill(child.pid, signal.SIGSTOP)
        time.sleep(0.3)
        pub.publish(String(data="unacknowledged"))

        timings = []
        for _ in range(10):
            t0 = time.monotonic()
            acked = pub.wait_for_all_acked(Duration(seconds=0))
            timings.append(time.monotonic() - t0)
            assert acked is False, "a sample the subscriber cannot acknowledge was reported as acknowledged"
        assert max(timings) < 0.05, f"a zero-timeout wait took up to {max(timings) * 1000:.1f} ms"

        t0 = time.monotonic()
        assert pub.wait_for_all_acked(Duration(seconds=0.3)) is False
        assert 0.25 <= time.monotonic() - t0 < 1.0, "a positive timeout must really wait"

        os.kill(child.pid, signal.SIGCONT)
        assert pub.wait_for_all_acked(Duration(seconds=5.0)) is True
    finally:
        try:
            os.kill(child.pid, signal.SIGCONT)
        except ProcessLookupError:
            pass
        child.terminate()
        child.wait(timeout=10)
        node.destroy_node()


def test_a_subscriber_that_cannot_acknowledge_ends_the_wait_with_a_warning(ros):
    """Real node, real reliable subscriber in another process that is stopped
    (so it can never acknowledge): the call ends after the limit, says
    ``acknowledged: false`` with a warning and still answers ``published``.
    Once the subscriber runs again, a new publish is acknowledged at once."""
    manager = _real_manager()
    topic = "/publish_ack_test/stopped_reader"
    child = subprocess.Popen([sys.executable, "-c", _STOPPABLE_SUBSCRIBER, topic])

    async def publish(outer_limit: float):
        t0 = time.monotonic()
        result = await asyncio.wait_for(
            manager.publish_to_topic(topic, STRING, {"data": "stop"}), timeout=outer_limit
        )
        return result, time.monotonic() - t0

    try:
        deadline = time.monotonic() + 15.0
        while manager.node.count_subscribers(topic) < 1 and time.monotonic() < deadline:
            time.sleep(0.05)
        assert manager.node.count_subscribers(topic) == 1, "the helper subscriber did not match"
        os.kill(child.pid, signal.SIGSTOP)
        time.sleep(0.3)

        with patch.object(_rm, "PUBLISH_ACK_TIMEOUT_SEC", 0.5):
            result, seconds = asyncio.run(publish(4.0))
        assert result["status"] == "published"
        assert result["acknowledged"] is False
        assert "warning" in result and "acknowledge" in result["warning"]
        assert 0.45 <= seconds < 2.0, f"the call ended after {seconds:.2f}s, the limit was 0.5 s"

        os.kill(child.pid, signal.SIGCONT)
        time.sleep(1.0)
        # Here the real limit applies (PUBLISH_ACK_TIMEOUT_SEC), so the outer bound is above it:
        # a slow runner must end in "acknowledged", never in this test's own timeout.
        result, seconds = asyncio.run(publish(_rm.PUBLISH_ACK_TIMEOUT_SEC + 3.0))
        assert result["acknowledged"] is True
        assert seconds < _rm.PUBLISH_ACK_TIMEOUT_SEC, "answered by the time limit, not by the acknowledgment"
    finally:
        try:
            os.kill(child.pid, signal.SIGCONT)
        except ProcessLookupError:
            pass
        child.terminate()
        child.wait(timeout=10)


class _Listener:
    def __init__(self, topic: str):
        self.node = rclpy.create_node("publish_ack_live_listener")
        self.received: list = []
        self.node.create_subscription(String, topic, lambda m: self.received.append(m.data), 100)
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


def _real_manager() -> ROS2Manager:
    manager = ROS2Manager()
    manager._discovery_warmed_up = True
    return manager


def test_single_publish_with_a_real_subscriber_is_acknowledged_and_received(ros):
    manager = _real_manager()
    topic = "/publish_ack_test/live_single"
    listener = _Listener(topic)

    async def scenario():
        with patch.object(_tools, "_ros_instance", manager):
            result = _json(await srv.call_tool("ros2_topic_publish", _single(topic, "stop-now")))
        await listener.pump(0.5)
        return result

    try:
        result = asyncio.run(scenario())
    finally:
        listener.close()

    assert result["status"] == "published"
    assert result["acknowledged"] is True
    assert result["subscribers"] == 1
    assert "warning" not in result
    assert listener.received == ["stop-now"]


def test_twenty_single_publishes_to_a_real_subscriber_all_arrive(ros):
    manager = _real_manager()
    topic = "/publish_ack_test/live_twenty"
    listener = _Listener(topic)

    async def scenario():
        results = []
        for i in range(20):
            results.append(await manager.publish_to_topic(topic, STRING, {"data": f"m{i}"}))
        await listener.pump(0.5)
        return results

    try:
        results = asyncio.run(scenario())
    finally:
        listener.close()

    assert [r["acknowledged"] for r in results] == [True] * 20
    assert listener.received == [f"m{i}" for i in range(20)]


def test_single_publish_without_a_subscriber_returns_promptly_and_acknowledged(ros):
    manager = _real_manager()
    topic = "/publish_ack_test/nobody_listens"

    async def scenario():
        t0 = time.monotonic()
        result = await manager.publish_to_topic(topic, STRING, {"data": "stop"})
        return result, time.monotonic() - t0

    result, seconds = asyncio.run(scenario())

    assert result["status"] == "published"
    assert result["acknowledged"] is True
    assert result["subscribers"] == 0, "the caller must see that nobody listens"
    assert "warning" not in result
    assert seconds < 0.5, f"a publish nobody listens to took {seconds:.2f}s"
