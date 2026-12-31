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
"""Defects that only showed when the changes of release 2612 came together. Real nodes, tools called as a client does.

- the discovery wait of the first call must not freeze the event loop, and must not change the order of publishes;
- ``ros2_service_call`` accepts every name ROS accepts (remapped, relative), and never calls a service under a name
  it did not check;
- a single message reaches a best-effort subscriber: a publisher needs a moment to connect before it publishes, and
  one before it goes. Without them 11 % (Fast DDS) and 19 % (Cyclone DDS) of 200 messages were lost, with them none;
- unusable numbers are refused or replaced by the default instead of waiting forever.
"""

import asyncio
import itertools
import json
import subprocess
import sys
import threading
import time

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from server import server as srv
from server import tools_ros2
from server.ros2_manager import ROS2Manager

FLOAT = "std_msgs/msg/Float64"


@pytest.fixture
def fresh_server(monkeypatch):
    """Start the ROS side like ``main`` does, with the given arguments, and forget it afterwards."""

    def start(*ros_args):
        if rclpy.ok():
            rclpy.shutdown()
        rclpy.init(args=["--ros-args", *ros_args] if ros_args else [])
        monkeypatch.setattr(tools_ros2, "_ros_instance", None)
        srv.configure_tools(read_only=False)

    yield start
    if rclpy.ok():
        rclpy.shutdown()


async def _call(name, **args):
    content = await srv.call_tool(name, args)
    return json.loads(content[0].text)


class Peer:
    """Another participant with its own context, spinning in a thread."""

    def __init__(self):
        self.context = rclpy.Context()
        rclpy.init(context=self.context, args=[])
        self.node = rclpy.create_node("combination_peer", context=self.context, use_global_arguments=False)
        self.executor = MultiThreadedExecutor(num_threads=2, context=self.context)
        self.executor.add_node(self.node)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self):
        while not self._stop.is_set():
            self.executor.spin_once(timeout_sec=0.02)

    def close(self):
        self._stop.set()
        self._thread.join(3.0)
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


# --- the first call ---------------------------------------------------------------------------------


def test_the_discovery_wait_of_a_first_publish_does_not_freeze_the_server(fresh_server, monkeypatch):
    monkeypatch.setenv("MCP_ROS_DISCOVERY_WARMUP", "true")
    monkeypatch.setenv("MCP_ROS_DISCOVERY_DELAY_SEC", "1.5")
    fresh_server()
    peer = Peer()
    got = []
    peer.node.create_subscription(Float64, "/first_call", lambda m: got.append(m.data), 10)

    async def scenario():
        gaps, last = [], time.monotonic()

        async def ticker():
            nonlocal last
            while True:
                await asyncio.sleep(0.02)
                now = time.monotonic()
                gaps.append(now - last)
                last = now

        tick = asyncio.create_task(ticker())
        # Sent while the server is still waiting: they must go out in the order they came in, the stop last.
        calls = []
        for value in (1.0, 2.0, 3.0, 0.0):
            calls.append(
                asyncio.create_task(
                    _call("ros2_topic_publish", topic_name="/first_call", message_type=FLOAT, data={"data": value})
                )
            )
            await asyncio.sleep(0.05)
        answers = await asyncio.gather(*calls)
        tick.cancel()
        return max(gaps), answers

    try:
        longest_gap, answers = asyncio.run(scenario())
        time.sleep(0.3)
    finally:
        peer.close()
    assert all(a["status"] == "published" for a in answers), answers
    assert longest_gap < 0.7, f"the event loop stood still for {longest_gap:.1f} s"
    assert got == [1.0, 2.0, 3.0, 0.0]


@pytest.mark.parametrize("value", ["nan", "inf", "-inf"])
@pytest.mark.parametrize("name", ["TIMEOUT_SEC", "DELAY_SEC", "STABLE_SEC", "POLL_SEC"])
def test_a_setting_that_is_not_a_finite_number_falls_back_to_the_default(fresh_server, monkeypatch, name, value):
    fresh_server()
    monkeypatch.setenv("MCP_ROS_DISCOVERY_WARMUP", "true")
    monkeypatch.setenv("MCP_ROS_DISCOVERY_TIMEOUT_SEC", "0.2")
    monkeypatch.setenv("MCP_ROS_DISCOVERY_DELAY_SEC", "0.1")
    monkeypatch.setenv(f"MCP_ROS_DISCOVERY_{name}", value)
    manager = ROS2Manager()
    done = threading.Event()
    threading.Thread(target=lambda: (manager.warm_up_discovery(), done.set()), daemon=True).start()
    assert done.wait(7.0), "the first call never ends"


# --- service names ----------------------------------------------------------------------------------


@pytest.fixture
def services():
    peer = Peer()
    called = []

    def answer(name):
        def reply(_req, res):
            called.append(name)
            res.success, res.message = True, name
            return res

        return reply

    for name in ("/answers", "/robot/relative", "/elsewhere"):
        peer.node.create_service(Trigger, name, answer(name))
    yield called
    peer.close()


def _call_service(name):
    deadline = time.monotonic() + 10
    while "/elsewhere" not in dict(tools_ros2.get_ros().node.get_service_names_and_types()):
        assert time.monotonic() < deadline
        time.sleep(0.05)
    return asyncio.run(
        _call("ros2_service_call", service_name=name, service_type="std_srvs/srv/Trigger", fields={}, force_call=True)
    )


@pytest.mark.parametrize(
    "asked,reached", [("/answers", "/answers"), ("/asked", "/answers"), ("relative", "/robot/relative")]
)
def test_a_service_can_be_called_by_every_name_ros_accepts(fresh_server, services, asked, reached):
    fresh_server("-r", "/asked:=/answers", "-r", "__ns:=/robot")
    out = _call_service(asked)
    assert reached in out.get("result", ""), out
    assert services == [reached]


def test_an_unknown_service_names_what_was_looked_for(fresh_server, services):
    fresh_server("-r", "/asked:=/not_there")
    out = _call_service("/asked")
    assert "/asked" in out["error"] and "/not_there" in out["error"], out
    assert "error" in _call_service("not a name")
    assert services == []


# --- best-effort subscribers -------------------------------------------------------------------------

ROBOT = """
import sys
import rclpy
from std_msgs.msg import Float64
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
rclpy.init()
node = rclpy.create_node("best_effort_robot")
qos = QoSProfile(depth=100, reliability=QoSReliabilityPolicy.BEST_EFFORT)
node.create_subscription(Float64, sys.argv[1], lambda m: print(m.data, flush=True), qos)
rclpy.spin(node)
"""


_topics = (f"/best_effort_cmd_{i}" for i in itertools.count())
CMD = {"topic": None}


@pytest.fixture
def robot(fresh_server, tmp_path):
    """A best-effort subscriber in its own process, on a topic of its own: a killed one stays in the graph for some
    seconds, and the next test would take it for its robot."""
    CMD["topic"] = next(_topics)
    fresh_server()
    out = tmp_path / "received"
    with open(out, "w") as sink:
        process = subprocess.Popen([sys.executable, "-c", ROBOT, CMD["topic"]], stdout=sink)
    node = tools_ros2.get_ros().node
    deadline = time.monotonic() + 15
    while not node.count_subscribers(CMD["topic"]):
        assert time.monotonic() < deadline
        time.sleep(0.05)
    time.sleep(1.0)
    yield lambda: [float(line) for line in out.read_text().split()]
    process.kill()
    process.wait()


def _publish(value, **more):
    return _call(
        "ros2_topic_publish", topic_name=CMD["topic"], message_type=FLOAT, data={"data": value}, **more
    )


def test_single_messages_reach_a_best_effort_subscriber(robot):
    async def scenario():
        return [await _publish(float(i)) for i in range(80)]

    answers = asyncio.run(scenario())
    time.sleep(0.5)
    received = robot()
    assert len(received) >= 78, f"{80 - len(received)} of 80 messages lost"
    assert received == sorted(received)
    assert all("cannot confirm" in a["note"] for a in answers), answers[0]


def test_the_stop_is_the_last_message_a_best_effort_subscriber_gets(robot):
    """The pause before the stop must neither let the old command run on nor let another message slip behind it."""

    async def scenario():
        drive = asyncio.create_task(_publish(1.0, frequency=100, duration=10))
        await asyncio.sleep(1.0)
        nudge = asyncio.create_task(_publish(0.5))
        await asyncio.sleep(0.01)
        start = time.monotonic()
        stop = await _publish(0.0)
        took = time.monotonic() - start
        return await drive, await nudge, stop, took

    drive, nudge, stop, took = asyncio.run(scenario())
    time.sleep(0.5)
    received = robot()
    assert drive["status"] == "stopped" and nudge["status"] == stop["status"] == "published"
    # 0.5 was hurried by the stop, so it may get lost, but it never comes later.
    assert received[-1] == 0.0 and set(received[:-1]) <= {1.0, 0.5}, received[-5:]
    assert took < 1.0


def test_a_drive_asked_for_after_a_stop_starts_after_it(robot):
    """The stop pauses before its message goes out. A newer drive must not slip in front of it."""

    async def scenario():
        stop = asyncio.create_task(_publish(0.0))
        await asyncio.sleep(0.02)
        drive = asyncio.create_task(_publish(2.0, frequency=50, duration=0.5))
        return await stop, await drive

    asyncio.run(scenario())
    time.sleep(0.5)
    received = robot()
    # The stop was hurried by the drive, so it may get lost, but it never comes later.
    assert 2.0 in received and 0.0 not in received[received.index(2.0) :], received


def _cancel():
    return _call("ros2_topic_publish", topic_name=CMD["topic"], message_type=FLOAT, data={}, cancel_active_publish=True)


@pytest.mark.parametrize("several", [False, True], ids=["one topic", "several topics"])
def test_a_cancel_stops_a_drive_that_was_asked_for_during_a_pause(robot, several):
    async def drive():
        if several:
            config = {"topic_name": CMD["topic"], "message_type": FLOAT, "data": {"data": 2.0}}
            return await srv.call_tool(
                "ros2_publish_multiple_topics", {"topics": [{**config, "frequency": 50, "duration": 1.5}]}
            )
        return await _publish(2.0, frequency=50, duration=1.5)

    async def scenario():
        nudge = asyncio.create_task(_publish(0.5))
        await asyncio.sleep(0.02)
        driving = asyncio.create_task(drive())
        await asyncio.sleep(0.02)
        answer = await _cancel()
        await asyncio.gather(nudge, driving)
        return answer

    answer = asyncio.run(scenario())
    time.sleep(0.5)
    assert answer["was_active"] is True, answer
    assert robot().count(2.0) <= 3, "the drive ran on after the cancel"


@pytest.mark.parametrize("timed", [False, True], ids=["single stop", "timed stop"])
def test_a_stop_never_waits_behind_the_messages_of_others(robot, timed):
    async def scenario():
        others = [asyncio.create_task(_publish(float(i))) for i in range(1, 21)]
        await asyncio.sleep(0.01)
        start = time.monotonic()
        stop = asyncio.create_task(_publish(0.0, **({"frequency": 20, "duration": 0.2} if timed else {})))
        while 0.0 not in robot() and time.monotonic() - start < 4:
            await asyncio.sleep(0.005)
        took = time.monotonic() - start
        answers = await asyncio.gather(stop, *others)
        return took, answers

    took, answers = asyncio.run(scenario())
    time.sleep(0.5)
    assert all(a["status"] == "published" for a in answers), answers
    assert took < 1.0, f"the stop reached the robot after {took:.2f} s"
    received = robot()
    assert received[-1] == 0.0 and received == sorted(received, key=lambda v: (v == 0.0, v)), received


def test_a_stop_after_a_waiting_drive_is_not_held_up_by_it(robot):
    async def scenario():
        nudge = asyncio.create_task(_publish(0.5))
        await asyncio.sleep(0.01)
        drive = asyncio.create_task(_publish(2.0, frequency=50, duration=5))
        await asyncio.sleep(0.01)
        start = time.monotonic()
        stop = await _publish(0.0)
        return await nudge, await drive, stop, time.monotonic() - start

    nudge, drive, stop, took = asyncio.run(scenario())
    time.sleep(0.5)
    assert (nudge["status"], drive["status"], stop["status"]) == ("published", "stopped", "published")
    assert took < 1.0, f"{took:.2f} s"
    assert robot()[-1] == 0.0


def test_a_withdrawn_message_is_not_sent_later(robot):
    async def scenario():
        withdrawn = asyncio.create_task(_publish(9.0))
        await asyncio.sleep(0.03)
        withdrawn.cancel()
        await asyncio.gather(withdrawn, return_exceptions=True)
        assert tools_ros2.get_ros()._timed_publish_registry._pausing == {}
        return await _publish(0.0)

    assert asyncio.run(scenario())["status"] == "published"
    time.sleep(0.5)
    assert robot() == [0.0]


def test_a_best_effort_publisher_lives_before_and_after_its_message(robot, monkeypatch):
    """The loss is rare and depends on the machine, so the pauses are checked as well."""
    node = tools_ros2.get_ros().node
    times = {}
    create, destroy = node.create_publisher, node.destroy_publisher

    def recording_create(*args, **kwargs):
        publisher = create(*args, **kwargs)
        send = publisher.publish

        def recording_send(message):
            times["sent"] = time.monotonic()
            send(message)

        publisher.publish = recording_send
        times["created"] = time.monotonic()
        return publisher

    def recording_destroy(publisher):
        times["destroyed"] = time.monotonic()
        return destroy(publisher)

    monkeypatch.setattr(node, "create_publisher", recording_create)
    monkeypatch.setattr(node, "destroy_publisher", recording_destroy)
    asyncio.run(_publish(1.0))
    assert times["sent"] - times["created"] >= 0.09
    assert times["destroyed"] - times["sent"] >= 0.09


# --- numbers ----------------------------------------------------------------------------------------


def test_a_negative_listening_time_is_refused(fresh_server):
    fresh_server()
    manager = ROS2Manager()
    for answer in (
        manager.action_subscribe_status("/nothing", duration_sec=-5.0),
        manager.action_subscribe_feedback("/nothing", "example_interfaces/action/Fibonacci", duration_sec=-5.0),
    ):
        assert "duration_sec" in answer.get("error", ""), answer


def test_several_topics_take_the_defaults_for_missing_numbers(fresh_server):
    from server.ros2_manager_extended import ExtendedROS2Manager

    fresh_server()
    manager = ROS2Manager()
    node = rclpy.create_node("listener")
    got = []
    node.create_subscription(Float64, "/defaults", lambda m: got.append(m.data), 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    config = {"topic_name": "/defaults", "message_type": FLOAT, "data": {"data": 7.0}, "frequency": None, "duration": 0.5}
    result = asyncio.run(ExtendedROS2Manager(manager).publish_multiple_topics([config]))
    assert result == {"/defaults": "Publishing started"}
    end = time.monotonic() + 1.0
    while time.monotonic() < end and not got:
        executor.spin_once(timeout_sec=0.05)
    assert got == [7.0]
