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
"""An accepted goal must be reported with the id that cancels it.

``ClientGoalHandle.goal_id.uuid`` is a numpy array on a real system, which the mocked tests (plain bytes)
do not show: the answer carried ``"goal_id": null`` and the caller could not cancel the goal.
"""

import threading
import time

import pytest
import rclpy
from example_interfaces.action import Fibonacci
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from server.ros2_manager import ROS2Manager

ACTION_NAME = "/goal_id_fibonacci"
ACTION_TYPE = "example_interfaces/action/Fibonacci"


@pytest.fixture
def manager():
    if not rclpy.ok():
        rclpy.init()
    m = ROS2Manager()
    m._discovery_warmed_up = True
    yield m
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def slow_server(manager):
    """A Fibonacci server whose goals run until they are cancelled. Yields the ids it cancelled."""
    node = rclpy.create_node("slow_fibonacci")
    cancelled: list[str] = []
    stop = threading.Event()

    def execute(handle):
        deadline = time.monotonic() + 20.0
        while not (handle.is_cancel_requested or stop.is_set() or time.monotonic() > deadline):
            handle.publish_feedback(Fibonacci.Feedback(sequence=[0, 1, 1]))
            time.sleep(0.02)
        if handle.is_cancel_requested:
            handle.canceled()
            cancelled.append(bytes(handle.goal_id.uuid).hex())
        else:
            handle.abort()
        return Fibonacci.Result()

    # Reentrant, so the cancel request is served while a goal is executing.
    server = ActionServer(
        node,
        Fibonacci,
        ACTION_NAME,
        execute,
        callback_group=ReentrantCallbackGroup(),
        cancel_callback=lambda _goal: CancelResponse.ACCEPT,
    )
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def spin():
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.05)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    yield cancelled
    stop.set()
    thread.join(5.0)
    executor.shutdown()
    server.destroy()
    node.destroy_node()


def test_an_accepted_goal_is_reported_with_the_id_that_cancels_it(manager, slow_server):
    first = manager.send_action_goal(ACTION_NAME, ACTION_TYPE, {"order": 3}, wait_for_result=False)
    second = manager.send_action_goal(ACTION_NAME, ACTION_TYPE, {"order": 4}, wait_for_result=False)

    for response in (first, second):
        assert response["accepted"] is True, response
        assert isinstance(response["goal_id"], str), response
        assert len(response["goal_id"]) == 32
        int(response["goal_id"], 16)

    cancel = manager.cancel_action_goal(manager.node, ACTION_NAME, first["goal_id"])

    assert cancel.get("return_code_text") == "ERROR_NONE", cancel
    assert [goal["goal_id"] for goal in cancel["goals_canceling"]] == [first["goal_id"]]
    deadline = time.monotonic() + 10.0
    while not slow_server:
        assert time.monotonic() < deadline, "the server never cancelled the goal"
        time.sleep(0.02)
    assert slow_server == [first["goal_id"]]


# --- calls do not share a spinning node --------------------------------------------------------------
#
# All service and action calls used to spin the server's one node under one lock. A publisher destroyed on the
# event loop at that moment could leave the node's callback group locked for good (every later call timed out),
# and one hung service call held up a cancel. Each call now brings its own node, as ros2_topic_subscribe does.


def _start_silent_service(name):
    from std_srvs.srv import Trigger

    node = rclpy.create_node("silent_service")
    node.create_service(Trigger, name, lambda _req, res: res)  # discoverable, never spun, never answers
    return node


def test_a_hung_service_call_does_not_hold_up_a_cancel(manager, slow_server):
    silent = _start_silent_service("/hangs")
    goal = manager.send_action_goal(ACTION_NAME, ACTION_TYPE, {"order": 3}, wait_for_result=False)
    hung = threading.Thread(
        target=lambda: manager.call_service("/hangs", "std_srvs/srv/Trigger", {}, timeout_sec=6.0), daemon=True
    )
    hung.start()
    time.sleep(1.0)
    start = time.monotonic()
    cancel = manager.cancel_action_goal(manager.node, ACTION_NAME, goal["goal_id"], wait_timeout_sec=3.0)
    took = time.monotonic() - start
    assert cancel.get("return_code_text") == "ERROR_NONE", cancel
    assert took < 2.0, f"the cancel took {took:.1f} s"
    assert hung.is_alive(), "the service call ended early, this proves nothing"
    hung.join(10.0)
    silent.destroy_node()


def _every_call(manager):
    """Each tool path that talks to a service or an action, good and bad cases."""
    manager.call_service("/tidy_hangs", "std_srvs/srv/Trigger", {}, timeout_sec=0.3)
    manager.call_service("/not_there", "std_srvs/srv/Trigger", {}, timeout_sec=0.3)
    goal = manager.send_action_goal(ACTION_NAME, ACTION_TYPE, {"order": 3}, wait_for_result=False)
    assert goal["accepted"] is True, goal
    waited = manager.send_action_goal(ACTION_NAME, ACTION_TYPE, {"order": 3}, wait_for_result=True, timeout_sec=0.5)
    assert waited["goal_id"], waited
    status = manager.action_subscribe_status(ACTION_NAME, duration_sec=2.0, max_messages=1)
    assert goal["goal_id"] in {st["goal_id"] for frame in status["frames"] for st in frame["statuses"]}, status
    feedback = manager.action_subscribe_feedback(
        ACTION_NAME, ACTION_TYPE, goal_id_hex=goal["goal_id"], duration_sec=2.0, max_messages=3
    )
    assert len(feedback["messages"]) == 3, feedback
    assert {m["goal_id"] for m in feedback["messages"]} == {goal["goal_id"]}, feedback
    cancel = manager.cancel_action_goal(manager.node, ACTION_NAME, goal["goal_id"])
    assert cancel.get("return_code_text") == "ERROR_NONE", cancel
    result = manager.action_request_result(ACTION_NAME, ACTION_TYPE, goal["goal_id"], timeout_sec=5.0)
    assert result.get("status") == "CANCELED", result


def test_the_servers_node_is_never_spun_and_nothing_is_left_behind(manager, slow_server, monkeypatch):
    from rclpy.executors import Executor
    from rclpy.node import Node

    silent = _start_silent_service("/tidy_hangs")
    spun, created, destroyed = [], [], []
    add_node, init, destroy = Executor.add_node, Node.__init__, Node.destroy_node

    def recording_add(self, node):
        spun.append(node)
        return add_node(self, node)

    def recording_init(self, *args, **kwargs):
        init(self, *args, **kwargs)
        created.append(id(self))
        keep.append(self)

    def recording_destroy(self):
        destroyed.append(id(self))
        return destroy(self)

    keep = []  # ids stay unique while the objects live
    monkeypatch.setattr(Executor, "add_node", recording_add)
    monkeypatch.setattr(Node, "__init__", recording_init)
    monkeypatch.setattr(Node, "destroy_node", recording_destroy)

    def entities():
        n = manager.node
        return [len(list(x)) for x in (n.clients, n.waitables, n.subscriptions, n.publishers)]

    before = entities()
    _every_call(manager)
    assert manager.node not in spun
    assert created, "no call brought its own node"
    assert sorted(created) == sorted(set(destroyed) & set(created)), "a call left its node behind"
    assert entities() == before
    silent.destroy_node()


PONG_NODE = """
import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def reply(_req, res):
    res.success, res.message = True, "pong"
    return res


rclpy.init()
node = rclpy.create_node("busy_peer")
node.create_service(Trigger, "/pong", reply)
node.create_subscription(String, "/storm", lambda _m: None, 10)
rclpy.spin(node)
"""


def test_service_calls_survive_publishers_that_come_and_go(manager):
    """Publishers are created and destroyed on the event loop while three threads call. The peer is a process of its own, as
    a robot is, and the loop pauses 2 ms: without a pause Fast DDS itself drops many service replies.
    That the server's node cannot be locked by this is pinned by the test above; this one is the whole path."""
    import asyncio
    import subprocess
    import sys

    peer = subprocess.Popen([sys.executable, "-c", PONG_NODE])
    results, publishes = [], []

    def calls():
        # Until enough has overlapped, however fast this machine is.
        end = time.monotonic() + 60
        mine = []
        while (len(mine) < 100 or len(publishes) < 100) and time.monotonic() < end:
            mine.append(manager.call_service("/pong", "std_srvs/srv/Trigger", {}, timeout_sec=5.0))
        results.extend(mine)

    async def storm():
        workers = [asyncio.create_task(asyncio.to_thread(calls)) for _ in range(3)]
        while not all(worker.done() for worker in workers):
            publishes.append(await manager.publish_to_topic("/storm", "std_msgs/msg/String", {"data": "x"}))
            await asyncio.sleep(0.002)
        for worker in workers:
            await worker

    try:
        deadline = time.monotonic() + 15
        while not any(name == "/pong" for name, _ in manager.node.get_service_names_and_types()):
            assert time.monotonic() < deadline, "the peer never came up"
            time.sleep(0.05)
        asyncio.run(storm())
        after = [manager.call_service("/pong", "std_srvs/srv/Trigger", {}, timeout_sec=5.0) for _ in range(10)]
    finally:
        peer.kill()
        peer.wait()
    assert len(results) >= 300 and len(publishes) >= 100
    assert all(p.get("status") == "published" for p in publishes), publishes[:3]
    lost = [r for r in results if "pong" not in r.get("result", "")]
    # The middleware itself drops a reply now and then under this load (seen on CI machines only, with every distro):
    # single timeouts, reported as such. What must never happen is that the server is stuck from then on.
    assert all("timed out: no reply" in r.get("error", "") for r in lost), lost
    assert len(lost) <= 0.05 * len(results), f"{len(lost)} of {len(results)} calls got no reply"
    assert all("pong" in r.get("result", "") for r in after), after
