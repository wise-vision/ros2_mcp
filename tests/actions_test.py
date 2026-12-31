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
"""Action goals: one that is on its way is never lost track of, and a cancel is claimed only when the server says so.

Names follow the remappings, unusable waits are refused, and a call leaves nothing behind and never spins the
server's node.
"""

import threading
import time

import pytest
import rclpy
from builtin_interfaces.msg import Time
from example_interfaces.action import Fibonacci
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.action.client import ClientGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.client import Client
from rclpy.executors import Executor
from rclpy.node import Node
from ros_helpers import wait_for, within
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger

from server import ros2_manager as rm

ACTION_TYPE = "example_interfaces/action/Fibonacci"
TRIGGER = "std_srvs/srv/Trigger"


class _Server:
    """A Fibonacci server whose goals run until they are cancelled."""

    def __init__(self, node, name: str, cancel: CancelResponse):
        self.name = name
        self.accepted: list[str] = []
        self.cancelled: list[str] = []
        self.ended: list[str] = []
        self.stop = threading.Event()
        self.action_server = ActionServer(
            node,
            Fibonacci,
            name,
            self._execute,
            callback_group=ReentrantCallbackGroup(),  # a cancel is served while a goal runs
            cancel_callback=lambda _goal: cancel,
        )

    def _execute(self, handle):
        goal_id = bytes(handle.goal_id.uuid).hex()
        self.accepted.append(goal_id)
        deadline = time.monotonic() + 20.0
        while not (handle.is_cancel_requested or self.stop.is_set() or time.monotonic() > deadline):
            handle.publish_feedback(Fibonacci.Feedback(sequence=[0, 1]))
            time.sleep(0.02)
        if handle.is_cancel_requested:
            handle.canceled()
            self.cancelled.append(goal_id)
        else:
            handle.abort()
        self.ended.append(goal_id)
        return Fibonacci.Result()


@pytest.fixture
def serve(peer):
    servers: list[_Server] = []

    def start(name: str = "/goals", cancel: CancelResponse = CancelResponse.ACCEPT) -> _Server:
        servers.append(_Server(peer.node, name, cancel))
        return servers[-1]

    yield start
    for server in servers:
        server.stop.set()
        wait_for(lambda: len(server.ended) == len(server.accepted), "the goals ended")
        server.action_server.destroy()  # destroy_node leaves it, and the next test would find it


@pytest.fixture
def silent(manager):
    """A node whose servers can be discovered and never answer, because nobody spins it."""
    node = rclpy.create_node("silent_servers")
    yield node
    node.destroy_node()


@pytest.fixture
def silent_action(silent):
    server = ActionServer(silent, Fibonacci, "/silent_action", lambda handle: Fibonacci.Result())
    yield "/silent_action"
    server.destroy()


def test_cancel_by_id_cancels_that_goal(manager, serve):
    server = serve()
    first, second, third = [manager.send_action_goal(server.name, ACTION_TYPE, {"order": n}) for n in (3, 4, 5)]
    for response in (first, second, third):
        assert response["accepted"] is True, response
        assert len(response["goal_id"]) == 32 and int(response["goal_id"], 16), response

    cancel = manager.cancel_action_goal(manager.node, server.name, first["goal_id"])

    assert cancel.get("return_code_text") == "ERROR_NONE", cancel
    assert [goal["goal_id"] for goal in cancel["goals_canceling"]] == [first["goal_id"]]
    wait_for(lambda: server.cancelled, "the server cancelled the goal")
    assert server.cancelled == [first["goal_id"]]

    cancel = manager.cancel_action_goal(manager.node, server.name, cancel_all=True)
    rest = {second["goal_id"], third["goal_id"]}
    assert {goal["goal_id"] for goal in cancel["goals_canceling"]} == rest, cancel
    wait_for(lambda: set(server.cancelled) == {first["goal_id"], *rest}, "all goals were cancelled")


# --- errors after the send ----------------------------------------------------------------------------


def test_an_error_right_after_the_send_names_the_goal(manager, serve, monkeypatch):
    server = serve()
    sent: list[str] = []
    real = ActionClient.send_goal_async

    def send_then_fail(self, goal, *args, **kwargs):
        sent.append(bytes(kwargs["goal_uuid"].uuid).hex())
        real(self, goal, *args, **kwargs)
        wait_for(lambda: server.accepted, "the request arrived")  # it breaks while waiting
        raise RuntimeError("the wait broke")

    monkeypatch.setattr(ActionClient, "send_goal_async", send_then_fail)

    response = manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3})

    assert "the wait broke" in response["error"]
    assert "may be running" in response["error"]
    assert [response["goal_id"]] == sent
    assert "cancel_confirmed" not in response, "nobody asked to wait, so nothing is cancelled"
    wait_for(lambda: server.accepted == sent, "the server ran the goal")
    assert server.cancelled == []


@pytest.mark.parametrize(
    "broken, cancel",
    [("raises", CancelResponse.ACCEPT), ("raises", CancelResponse.REJECT), ("no result", CancelResponse.ACCEPT)],
)
def test_an_error_while_waiting_for_the_result_cancels_the_goal(manager, serve, monkeypatch, broken, cancel):
    def get_result_async(_handle):
        if broken == "raises":
            raise RuntimeError("the wait broke")
        future = rclpy.task.Future()
        future.set_result(None)
        return future

    server = serve(cancel=cancel)
    monkeypatch.setattr(ClientGoalHandle, "get_result_async", get_result_async)

    response = manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3}, wait_for_result=True)

    confirmed = cancel == CancelResponse.ACCEPT
    assert "may be running" in response.get("error", ""), response
    assert response["accepted"] is True
    assert response["cancel_confirmed"] is confirmed, response
    if confirmed:
        wait_for(lambda: server.cancelled == [response["goal_id"]], "the server cancelled the goal")
    else:
        assert "not confirmed" in response["error"] and response["goal_id"] in response["error"]


@pytest.mark.parametrize("cancel", [CancelResponse.ACCEPT, CancelResponse.REJECT])
def test_a_result_timeout_says_whether_the_cancel_worked(manager, serve, cancel):
    server = serve(cancel=cancel)

    response = manager.send_action_goal(
        server.name, ACTION_TYPE, {"order": 3}, wait_for_result=True, timeout_sec=0.5
    )

    confirmed = cancel == CancelResponse.ACCEPT
    assert response["status"] == "TIMEOUT", response
    assert response["cancel_confirmed"] is confirmed, response
    assert ("may still be running" in response.get("warning", "")) is not confirmed, response


def test_a_huge_result_timeout_does_not_cancel_the_goal(manager, serve):
    server = serve()
    box: list = []
    thread = threading.Thread(
        target=lambda: box.append(
            manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3}, wait_for_result=True, timeout_sec=1e300)
        ),
        daemon=True,
    )
    thread.start()
    wait_for(lambda: server.accepted, "the goal was accepted")
    thread.join(0.5)
    assert thread.is_alive() and server.cancelled == [], box
    manager.cancel_action_goal(manager.node, server.name, server.accepted[0])
    thread.join(10.0)
    assert box and box[0]["status"] == "CANCELED", box


def test_an_unanswered_goal_request_ends_in_an_error_that_names_the_goal(manager, silent_action, monkeypatch):
    monkeypatch.setattr(rm, "GOAL_RESPONSE_TIMEOUT_SEC", 1.0)

    result = within(8.0, lambda: manager.send_action_goal(silent_action, ACTION_TYPE, {"order": 3}))

    assert "timed out" in result["error"], result
    assert len(result["goal_id"]) == 32  # the robot may still accept it: the caller needs the id to cancel
    assert result.get("accepted") is not True


def test_a_cancel_that_is_never_answered_is_not_confirmed(manager, silent_action):
    response = within(
        8.0, lambda: manager.cancel_action_goal(manager.node, silent_action, "0" * 31 + "1", wait_timeout_sec=2.0)
    )

    assert "not confirmed" in response["error"], response
    assert "may still be cancelled later" in response["error"], response


def test_action_status_reports_its_own_errors(manager, monkeypatch):
    def broken(*_args):
        raise RuntimeError("no qos today")

    assert manager.action_subscribe_status("") == {"error": "action_name is required"}
    monkeypatch.setattr(manager, "get_qos_profile_for_topic", broken)
    assert manager.action_subscribe_status("/fibonacci") == {"error": "no qos today"}


# --- names and the simulation clock -------------------------------------------------------------------


def test_every_action_tool_follows_the_remapping_once(new_manager, serve):
    # Not remapping ends on "/aliased", remapping twice on "/elsewhere".
    manager = new_manager("-r", "/aliased:=/real", "-r", "/real:=/elsewhere")
    server = serve("/real")

    goal_id = manager.send_action_goal("/aliased", ACTION_TYPE, {"order": 3})["goal_id"]
    frames = manager.action_subscribe_status("/aliased", duration_sec=3.0, max_messages=1)["frames"]
    assert goal_id in {status["goal_id"] for frame in frames for status in frame["statuses"]}, frames
    feedback = manager.action_subscribe_feedback("/aliased", ACTION_TYPE, duration_sec=5.0, max_messages=1)
    assert [m["goal_id"] for m in feedback["messages"]] == [goal_id], feedback
    cancel = manager.cancel_action_goal(manager.node, "/aliased", goal_id)
    assert cancel.get("return_code") == 0, cancel
    result = manager.action_request_result("/aliased", ACTION_TYPE, goal_id, timeout_sec=5.0)
    assert result.get("status") == "CANCELED", result

    timed = manager.send_action_goal("/aliased", ACTION_TYPE, {"order": 3}, wait_for_result=True, timeout_sec=0.5)
    assert timed["cancel_confirmed"] is True, timed
    wait_for(lambda: server.cancelled == [goal_id, timed["goal_id"]], "the server cancelled both goals")


def test_a_remapped_simulation_clock_reaches_the_feedback(new_manager, serve, peer):
    manager = new_manager("-p", "use_sim_time:=true", "-r", "/clock:=/sim/clock")
    server = serve()
    clock = peer.node.create_publisher(Clock, "/sim/clock", 10)
    peer.node.create_timer(0.02, lambda: clock.publish(Clock(clock=Time(sec=12345))))

    manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3})
    feedback = manager.action_subscribe_feedback(server.name, ACTION_TYPE, duration_sec=10.0, max_messages=100)

    assert feedback["messages"], feedback
    assert any(m["recv_stamp"]["sec"] == 12345 for m in feedback["messages"]), feedback["messages"][-1]


# --- waits that cannot work ---------------------------------------------------------------------------


@pytest.mark.parametrize("bad", [-1.0, 0.0, float("nan"), float("inf")])
def test_a_wait_that_is_not_a_positive_number_is_refused_before_anything_is_sent(manager, serve, bad):
    server = serve()
    answers = within(
        8.0,
        lambda: [
            manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3}, wait_for_result=True, timeout_sec=bad),
            manager.cancel_action_goal(manager.node, server.name, "0" * 32, wait_timeout_sec=bad),
            manager.action_request_result(server.name, ACTION_TYPE, "0" * 32, timeout_sec=bad),
        ],
    )
    assert all("positive finite number" in answer.get("error", "") for answer in answers), answers
    assert server.accepted == []


@pytest.mark.parametrize("bad", [-5.0, float("nan"), float("inf"), None, True])
def test_no_action_tool_can_be_told_to_listen_forever(manager, bad):
    answers = within(
        6.0,
        lambda: [
            manager.action_subscribe_status("/nothing", duration_sec=bad),
            manager.action_subscribe_feedback("/nothing", ACTION_TYPE, duration_sec=bad),
            manager.action_request_result("/nothing", ACTION_TYPE, "0" * 32, wait_for_service_sec=bad),
        ],
    )
    assert all("finite number" in answer.get("error", "") for answer in answers), answers


# --- calls bring their own node -----------------------------------------------------------------------


def test_a_hung_service_call_does_not_hold_up_a_cancel(manager, serve, silent, monkeypatch):
    server = serve()
    silent.create_service(Trigger, "/hangs", lambda _req, res: res)
    wait_for(lambda: "/hangs" in dict(manager.node.get_service_names_and_types()), "/hangs showed up")
    goal = manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3})
    sent = threading.Event()
    call_async = Client.call_async

    def recording(self, request):
        future = call_async(self, request)
        sent.set()
        return future

    monkeypatch.setattr(Client, "call_async", recording)
    hung = threading.Thread(
        target=lambda: manager.call_service("/hangs", TRIGGER, {}, timeout_sec=30.0), daemon=True
    )
    hung.start()
    try:
        assert sent.wait(10.0), "the service call never went out"
        cancel = manager.cancel_action_goal(manager.node, server.name, goal["goal_id"])
        assert cancel.get("return_code_text") == "ERROR_NONE", cancel
        assert hung.is_alive(), "the cancel waited for the hung service call"
    finally:
        for _ in range(100):  # now it is answered
            if hung.is_alive():
                rclpy.spin_once(silent, timeout_sec=0.1)
    assert not hung.is_alive(), "the service call never ended"


def test_the_servers_node_is_never_spun_and_nothing_is_left_behind(manager, serve, silent, monkeypatch):
    server = serve()
    silent.create_service(Trigger, "/hangs", lambda _req, res: res)
    spun, nodes, destroyed_nodes, clients, destroyed_clients = [], [], [], [], []
    add_node = Executor.add_node

    def record(cls, method, seen):
        real = getattr(cls, method)

        def recording(self, *args, **kwargs):
            seen.append(self)
            return real(self, *args, **kwargs)

        monkeypatch.setattr(cls, method, recording)

    monkeypatch.setattr(Executor, "add_node", lambda self, node: spun.append(node) or add_node(self, node))
    record(Node, "__init__", nodes)
    record(Node, "destroy_node", destroyed_nodes)
    record(ActionClient, "__init__", clients)
    record(ActionClient, "destroy", destroyed_clients)

    for name in ("/hangs", "/not_there"):
        within(8.0, lambda: manager.call_service(name, TRIGGER, {}, timeout_sec=0.3))
    goal_id = manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3})["goal_id"]
    waited = manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3}, wait_for_result=True, timeout_sec=0.5)
    assert waited["goal_id"], waited
    status = manager.action_subscribe_status(server.name, duration_sec=2.0, max_messages=1)
    assert status["frames"], status
    feedback = manager.action_subscribe_feedback(
        server.name, ACTION_TYPE, goal_id_hex=goal_id, duration_sec=2.0, max_messages=3
    )
    assert [m["goal_id"] for m in feedback["messages"]] == [goal_id] * 3, feedback
    cancel = manager.cancel_action_goal(manager.node, server.name, goal_id)
    assert cancel.get("return_code_text") == "ERROR_NONE", cancel
    result = manager.action_request_result(server.name, ACTION_TYPE, goal_id, timeout_sec=5.0)
    assert result.get("status") == "CANCELED", result

    assert manager.node not in spun
    assert nodes and set(nodes) <= set(destroyed_nodes), "a call left its node behind"
    assert clients and set(clients) <= set(destroyed_clients), "a call left its action client behind"
