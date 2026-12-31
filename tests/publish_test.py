#!/usr/bin/env python3
#
#  Copyright (C) 2026 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""Publishing on real nodes: every name of a topic is stopped, no message gets lost, a stop is never held up."""

import asyncio
import itertools
import json
import os
import signal
import subprocess
import sys
import time

import pytest
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from ros_helpers import Listener, wait_for
from std_msgs.msg import String

from server import ros2_manager as rm
from server import server as srv
from server import tools_ros2
from server.ros2_manager_extended import ExtendedROS2Manager

STRING = "std_msgs/msg/String"
BEST_EFFORT = QoSProfile(depth=100, reliability=QoSReliabilityPolicy.BEST_EFFORT)

SUBSCRIBER = """
import sys
import rclpy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node("publish_test_robot")
qos = QoSProfile(depth=100, reliability=QoSReliabilityPolicy[sys.argv[2]])
node.create_subscription(String, sys.argv[1], lambda m: print(m.data, flush=True), qos)
rclpy.spin(node)
"""

_numbers = itertools.count()


@pytest.fixture
def serve(new_manager, monkeypatch):
    """``serve(*ros_args)``: a manager that the tools use."""

    def start(*ros_args):
        manager = new_manager(*ros_args)
        monkeypatch.setattr(tools_ros2, "_ros_instance", manager)
        return manager

    return start


@pytest.fixture
def listen(start_ros):
    listeners = []

    def create(topic, qos=100):
        listeners.append(Listener(String, topic, qos))
        return listeners[-1]

    yield create
    for listener in listeners:
        listener.close()


class Robot:
    """A subscriber in its own process, so that it can be stopped, on a topic of its own: a killed one stays in the
    graph for some seconds."""

    def __init__(self, reliability, out):
        self.topic = f"/publish_test/robot_{os.getpid()}_{next(_numbers)}"
        self._out = out
        with open(out, "w") as sink:
            self.process = subprocess.Popen([sys.executable, "-c", SUBSCRIBER, self.topic, reliability], stdout=sink)

    def received(self):
        return [line for line in self._out.read_text().split("\n")[:-1] if line != "ready"]

    def freeze(self):
        self.process.send_signal(signal.SIGSTOP)
        os.waitpid(self.process.pid, os.WUNTRACED)  # returns once it has stopped


@pytest.fixture
def robot(tmp_path):
    robots = []

    def start(manager, reliability):
        bot = Robot(reliability, tmp_path / f"received_{len(robots)}")
        robots.append(bot)
        probe = manager.node.create_publisher(String, bot.topic, 10)
        # Until a message really arrives: each side has to discover the other.
        wait_for(lambda: probe.publish(String(data="ready")) or "ready" in bot._out.read_text(), "the robot listens", 30)
        manager.node.destroy_publisher(probe)
        return bot

    yield start
    for bot in robots:
        bot.process.kill()
        bot.process.wait(10)


async def publish(topic, data="stop", **more):
    args = {"topic_name": topic, "message_type": STRING, "data": {"data": data}, **more}
    return json.loads((await srv.call_tool("ros2_topic_publish", args))[0].text)


def drive(topic, data="moving"):
    return asyncio.create_task(publish(topic, data, frequency=20, duration=8))


async def arrived(listener, data, count=5):
    await listener.pump(10.0, until=lambda: listener.received.count(data) >= count)
    assert listener.received.count(data) >= count, f"'{data}' does not reach the topic"


async def assert_silent(listener, data):
    await listener.pump(0.3)  # what was on the wire already
    before = listener.received.count(data)
    await listener.pump(0.5)
    assert listener.received.count(data) == before, f"'{data}' is still being published"


def on_new_publisher(manager, monkeypatch, change):
    """Call ``change(publisher, qos)`` on every publisher the server's node creates."""
    create = manager.node.create_publisher

    def creating(msg_type, topic, qos):
        publisher = create(msg_type, topic, qos)
        change(publisher, qos)
        return publisher

    monkeypatch.setattr(manager.node, "create_publisher", creating)


# --- stopping a timed publish -----------------------------------------------------------------------


@pytest.mark.parametrize(
    "drive_name,stop_name,cancel,several",
    [
        ("cmd_vel", "/robot1/cmd_vel", False, False),
        ("/robot1/cmd_vel", "cmd_vel", False, False),
        ("cmd_vel", " /robot1/cmd_vel ", True, False),
        ("cmd_vel", "/robot1/cmd_vel", False, True),
    ],
    ids=["relative_by_absolute", "absolute_by_relative", "cancel", "several_topics"],
)
def test_a_stop_under_another_name_stops_the_timed_publish(serve, listen, drive_name, stop_name, cancel, several):
    manager = serve("-r", "__ns:=/robot1")
    listener = listen("/robot1/cmd_vel")

    async def scenario():
        if several:
            config = {"topic_name": drive_name, "message_type": STRING, "data": {"data": "moving"}}
            extended = ExtendedROS2Manager(manager)
            driving = asyncio.create_task(
                extended.publish_multiple_topics([{**config, "frequency": 20, "duration": 8}])
            )
        else:
            driving = drive(drive_name)
        await arrived(listener, "moving")
        answer = await publish(stop_name, cancel_active_publish=cancel)
        assert answer["status"] == ("cancel_requested" if cancel else "published"), answer
        # The stopped call still gets a result: a cancelled request would get no reply.
        result = await asyncio.wait_for(driving, 2.0)
        await assert_silent(listener, "moving")
        return result

    result = asyncio.run(scenario())
    if several:
        assert result == {drive_name: "Publishing started"}
    else:
        assert result["status"] == "stopped", result
        assert result["stopped_by"] == ("cancel_active_publish" if cancel else "newer_publish")
        assert result["published_count"] >= 5 and result["elapsed_sec"] < 8
        assert {"data", "frequency", "duration"} <= set(result) and "acknowledged" not in result


def test_several_topics_stop_one_by_one_and_all_at_once_when_cancelled(serve, listen):
    extended = ExtendedROS2Manager(serve())
    names = ["/publish_test/arm", "/publish_test/base", "/publish_test/head"]
    arm, base, head = [listen(name) for name in names]
    configs = [
        {"topic_name": name, "message_type": STRING, "data": {"data": "moving"}, "frequency": 20, "duration": 20}
        for name in names
    ]

    async def scenario():
        driving = asyncio.create_task(extended.publish_multiple_topics(configs))
        for listener in (arm, base, head):
            await arrived(listener, "moving")
        await publish(names[0])
        await assert_silent(arm, "moving")
        for listener in (base, head):  # the others drive on
            await listener.pump(0.3)  # what was on the wire already
            await arrived(listener, "moving", listener.received.count("moving") + 5)
        driving.cancel()
        with pytest.raises(asyncio.CancelledError):
            await driving
        await assert_silent(base, "moving")
        await assert_silent(head, "moving")

    asyncio.run(scenario())


def test_a_replaced_timed_publish_leaves_its_successor_stoppable(serve, listen):
    serve()
    listener = listen("/publish_test/replaced")

    async def scenario():
        first = drive("/publish_test/replaced", "first")
        await arrived(listener, "first")
        second = drive("/publish_test/replaced", "second")
        assert (await asyncio.wait_for(first, 2.0))["stopped_by"] == "newer_publish"
        await assert_silent(listener, "first")
        await arrived(listener, "second")
        assert (await publish("/publish_test/replaced", cancel_active_publish=True))["was_active"] is True
        assert (await asyncio.wait_for(second, 2.0))["status"] == "stopped"

    asyncio.run(scenario())


def test_timed_publishes_on_different_topics_run_at_the_same_time(serve, listen):
    serve()
    listeners = [listen("/publish_test/left"), listen("/publish_test/right")]

    async def scenario():
        drives = [drive("/publish_test/left"), drive("/publish_test/right")]
        for listener in listeners:
            await arrived(listener, "moving")
        assert not any(driving.done() for driving in drives), "one timed publish waited for the other"
        for driving in drives:
            driving.cancel()
        await asyncio.gather(*drives, return_exceptions=True)

    asyncio.run(scenario())


def test_a_cancelled_request_stops_publishing(serve, listen):
    serve()
    listener = listen("/publish_test/cancelled")

    async def scenario():
        driving = drive("/publish_test/cancelled")
        await arrived(listener, "moving")
        driving.cancel()
        with pytest.raises(asyncio.CancelledError):
            await driving
        await assert_silent(listener, "moving")
        answer = await publish("/publish_test/cancelled", cancel_active_publish=True)
        assert answer["status"] == "no_active_timed_publish"

    asyncio.run(scenario())


# --- acknowledgment of reliable subscribers ---------------------------------------------------------


def test_the_publisher_is_removed_only_after_the_acknowledgment(manager, robot, monkeypatch):
    bot = robot(manager, "RELIABLE")
    events = []

    def record(publisher, _qos):
        send, acked = publisher.publish, publisher.wait_for_all_acked
        publisher.publish = lambda message: (events.append("publish"), send(message))
        publisher.wait_for_all_acked = lambda timeout: (events.append("wait"), acked(timeout))[1]

    destroy = manager.node.destroy_publisher
    on_new_publisher(manager, monkeypatch, record)
    monkeypatch.setattr(manager.node, "destroy_publisher", lambda p: (events.append("destroy"), destroy(p)))

    result = asyncio.run(manager.publish_to_topic(bot.topic, STRING, {"data": "stop"}))

    assert result == {"status": "published", "data": {"data": "stop"}, "acknowledged": True, "subscribers": 1}
    assert (events[0], events[-1], set(events[1:-1])) == ("publish", "destroy", {"wait"}), events
    wait_for(lambda: bot.received() == ["stop"], "the message arrived")

    events.clear()  # a timed publish does not wait for an acknowledgment
    asyncio.run(manager.publish_to_topic(bot.topic, STRING, {"data": "tick"}, frequency=20.0, duration=0.1))
    assert "publish" in events and "wait" not in events, events


def test_nobody_listening_is_reported_at_once(manager):
    call = manager.publish_to_topic("/publish_test/nobody", STRING, {"data": "stop"})
    result = asyncio.run(asyncio.wait_for(call, 2.0))
    assert result["acknowledged"] is True and result["subscribers"] == 0 and "warning" not in result


def test_a_failing_acknowledgment_check_is_not_an_error(manager, monkeypatch):
    def fail(_timeout):
        raise RuntimeError("publisher invalid")

    on_new_publisher(manager, monkeypatch, lambda publisher, _qos: setattr(publisher, "wait_for_all_acked", fail))
    result = asyncio.run(manager.publish_to_topic("/publish_test/broken_check", STRING, {"data": "stop"}))
    assert result["status"] == "published" and result["acknowledged"] is False and "warning" in result


def test_a_missing_acknowledgment_ends_with_a_warning_and_holds_up_nobody(serve, robot, monkeypatch):
    bot = robot(serve(), "RELIABLE")
    bot.freeze()
    monkeypatch.setattr(rm, "PUBLISH_ACK_TIMEOUT_SEC", 3.0)

    async def scenario():
        start = time.monotonic()
        waiting = asyncio.create_task(publish(bot.topic))
        await asyncio.sleep(0.1)
        other = await asyncio.wait_for(publish("/publish_test/other"), 5.0)
        assert other["status"] == "published" and not waiting.done(), "the wait blocked the event loop"
        return await asyncio.wait_for(waiting, 15.0), time.monotonic() - start

    result, took = asyncio.run(scenario())
    assert result["status"] == "published" and result["acknowledged"] is False
    assert "acknowledge" in result["warning"]
    assert 2.9 <= took < 12.0


def test_a_request_cancelled_during_the_wait_removes_its_publisher(manager, robot, monkeypatch):
    bot = robot(manager, "RELIABLE")
    bot.freeze()
    monkeypatch.setattr(rm, "PUBLISH_ACK_TIMEOUT_SEC", 10.0)

    async def scenario():
        task = asyncio.create_task(manager.publish_to_topic(bot.topic, STRING, {"data": "stop"}))
        await asyncio.sleep(0)  # it has published and now waits
        assert not task.done()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(task, 3.0)

    asyncio.run(scenario())
    assert not [p for p in manager.node.publishers if p.topic_name == bot.topic]


# --- QoS of the subscribers --------------------------------------------------------------------------


@pytest.mark.parametrize(
    "reliability,durability",
    [
        (QoSReliabilityPolicy.RELIABLE, QoSDurabilityPolicy.TRANSIENT_LOCAL),
        (QoSReliabilityPolicy.BEST_EFFORT, QoSDurabilityPolicy.VOLATILE),
    ],
    ids=["reliable_transient_local", "best_effort_volatile"],
)
def test_the_subscribers_qos_is_adopted_without_a_temporary_node(manager, listen, monkeypatch, reliability, durability):
    topic = f"/publish_test/qos_{reliability.name.lower()}"
    listener = listen(topic, QoSProfile(depth=5, reliability=reliability, durability=durability))
    wait_for(lambda: manager.node.get_subscriptions_info_by_topic(topic), "the subscriber is discovered")
    nodes, profiles = [], []
    init = Node.__init__

    def recording_init(node, name, *args, **kwargs):
        nodes.append(name)
        init(node, name, *args, **kwargs)

    monkeypatch.setattr(Node, "__init__", recording_init)
    on_new_publisher(manager, monkeypatch, lambda _publisher, qos: profiles.append((qos.reliability, qos.durability)))

    async def scenario():
        await manager.publish_to_topic(topic, STRING, {"data": "one"})
        await manager.publish_to_topic(topic, STRING, {"data": "tick"}, frequency=20.0, duration=0.1)
        await arrived(listener, "one", 1)

    asyncio.run(scenario())
    assert profiles == [(reliability, durability)] * 2
    assert nodes == [], "a publish created a node"


# --- best-effort subscribers --------------------------------------------------------------------------


def test_single_messages_reach_a_best_effort_subscriber(serve, robot):
    bot = robot(serve(), "BEST_EFFORT")

    async def scenario():
        return [await publish(bot.topic, str(i)) for i in range(10)]

    answers = asyncio.run(scenario())
    wait_for(lambda: len(bot.received()) >= 9, "at most one of 10 messages is lost")
    assert bot.received() == sorted(bot.received(), key=int)
    assert all("cannot confirm" in answer.get("note", "") for answer in answers), answers[0]


def test_a_best_effort_publisher_lives_before_and_after_its_message(manager, listen, monkeypatch):
    """The loss is rare and depends on the machine, so the pauses themselves are checked."""
    topic = "/publish_test/pauses"
    listen(topic, BEST_EFFORT)
    wait_for(lambda: manager.node.get_subscriptions_info_by_topic(topic), "the subscriber is discovered")
    times = {}

    def record(publisher, _qos):
        send = publisher.publish
        times["created"] = time.monotonic()
        publisher.publish = lambda message: (times.update(sent=time.monotonic()), send(message))

    destroy = manager.node.destroy_publisher
    on_new_publisher(manager, monkeypatch, record)
    monkeypatch.setattr(
        manager.node, "destroy_publisher", lambda p: (times.update(destroyed=time.monotonic()), destroy(p))
    )
    asyncio.run(manager.publish_to_topic(topic, STRING, {"data": "stop"}))
    assert times["sent"] - times["created"] >= 0.09
    assert times["destroyed"] - times["sent"] >= 0.09


@pytest.mark.parametrize("timing", [{}, {"frequency": 20, "duration": 0.1}], ids=["single_stop", "timed_stop"])
def test_a_stop_never_waits_behind_the_messages_of_others(serve, listen, monkeypatch, timing):
    """Each of the others pauses 0.1 s. Measured where it is sent: a best-effort message may get lost."""
    manager = serve()
    topic = "/publish_test/busy"
    listen(topic, BEST_EFFORT)
    wait_for(lambda: manager.node.get_subscriptions_info_by_topic(topic), "the subscriber is discovered")
    sent = {}

    def record(publisher, _qos):
        send = publisher.publish
        publisher.publish = lambda message: (sent.setdefault(message.data, time.monotonic()), send(message))

    on_new_publisher(manager, monkeypatch, record)

    async def scenario():
        others = [asyncio.create_task(publish(topic, str(i))) for i in range(30)]
        await asyncio.sleep(0.01)
        start = time.monotonic()
        stop = asyncio.create_task(publish(topic, **timing))
        return start, await asyncio.wait_for(asyncio.gather(stop, *others), 20.0)

    start, answers = asyncio.run(scenario())
    assert sent["stop"] - start < 1.5, "the stop waited for the others"
    assert all(answer["status"] == "published" for answer in answers), answers
