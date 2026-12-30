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
"""Once a goal request is out, no error may lose track of the goal: the robot may be moving.

The failures are injected above rclpy's spinning (in the send and in the request for the result), and the
server is a real one, so the cancels are real too.
"""

import threading
import time

import pytest
import rclpy
from example_interfaces.action import Fibonacci
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.action.client import ClientGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from server.ros2_manager import ROS2Manager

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


class _Server:
    """A Fibonacci server whose goals run until they are cancelled."""

    def __init__(self, name: str, cancel: CancelResponse):
        self.name = name
        self.accepted: list[str] = []
        self.cancelled: list[str] = []
        self._stop = threading.Event()
        self._node = rclpy.create_node("goal_errors_server")
        self._server = ActionServer(
            self._node,
            Fibonacci,
            name,
            self._execute,
            callback_group=ReentrantCallbackGroup(),
            cancel_callback=lambda _goal: cancel,
        )
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _execute(self, handle):
        goal_id = bytes(handle.goal_id.uuid).hex()
        self.accepted.append(goal_id)
        deadline = time.monotonic() + 20.0
        while not (handle.is_cancel_requested or self._stop.is_set() or time.monotonic() > deadline):
            time.sleep(0.02)
        if handle.is_cancel_requested:
            handle.canceled()
            self.cancelled.append(goal_id)
        else:
            handle.abort()
        return Fibonacci.Result()

    def _spin(self):
        while not self._stop.is_set():
            self._executor.spin_once(timeout_sec=0.05)

    def close(self):
        self._stop.set()
        self._thread.join(5.0)
        self._executor.shutdown()
        self._server.destroy()
        self._node.destroy_node()


@pytest.fixture
def server(manager):
    s = _Server("/goal_errors", CancelResponse.ACCEPT)
    yield s
    s.close()


@pytest.fixture
def stubborn_server(manager):
    s = _Server("/goal_errors_stubborn", CancelResponse.REJECT)
    yield s
    s.close()


def _wait_for(condition, what: str) -> None:
    deadline = time.monotonic() + 10.0
    while not condition():
        assert time.monotonic() < deadline, f"never happened: {what}"
        time.sleep(0.02)


def _raise_after_the_send(monkeypatch) -> list[str]:
    """``send_goal_async`` sends the request and then fails. Returns the ids that went out."""
    sent: list[str] = []
    real = ActionClient.send_goal_async

    def send(self, goal, *args, **kwargs):
        sent.append(bytes(kwargs["goal_uuid"].uuid).hex())
        real(self, goal, *args, **kwargs)
        raise RuntimeError("the wait broke")

    monkeypatch.setattr(ActionClient, "send_goal_async", send)
    return sent


def _raise_when_asked_for_the_result(monkeypatch):
    def get_result_async(_handle):
        raise RuntimeError("the wait broke")

    monkeypatch.setattr(ClientGoalHandle, "get_result_async", get_result_async)


def test_an_error_right_after_the_send_names_the_goal(manager, server, monkeypatch):
    sent = _raise_after_the_send(monkeypatch)

    response = manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3})

    assert "the wait broke" in response["error"]
    assert "may be running" in response["error"]
    assert [response["goal_id"]] == sent
    assert "cancel_confirmed" not in response, "nobody asked to wait, so nothing is cancelled"
    _wait_for(lambda: server.accepted == sent, "the server ran the goal")
    assert server.cancelled == []


def test_an_error_while_waiting_for_the_result_cancels_the_goal(manager, server, monkeypatch):
    _raise_when_asked_for_the_result(monkeypatch)

    response = manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3}, wait_for_result=True)

    assert "the wait broke" in response["error"]
    assert "may be running" in response["error"]
    assert response["accepted"] is True
    assert response["cancel_confirmed"] is True, response
    _wait_for(lambda: server.cancelled == [response["goal_id"]], "the server cancelled the goal")


def test_an_error_whose_cancel_is_rejected_says_so(manager, stubborn_server, monkeypatch):
    _raise_when_asked_for_the_result(monkeypatch)

    response = manager.send_action_goal(stubborn_server.name, ACTION_TYPE, {"order": 3}, wait_for_result=True)

    assert response["cancel_confirmed"] is False, response
    assert "not confirmed" in response["error"]
    assert response["goal_id"] in response["error"]


@pytest.mark.parametrize("fixture, confirmed", [("server", True), ("stubborn_server", False)])
def test_a_result_timeout_says_whether_the_cancel_worked(manager, request, fixture, confirmed):
    action = request.getfixturevalue(fixture)

    response = manager.send_action_goal(
        action.name, ACTION_TYPE, {"order": 3}, wait_for_result=True, timeout_sec=0.5
    )

    assert response["status"] == "TIMEOUT", response
    assert response["cancel_confirmed"] is confirmed, response
    assert ("may still be running" in response.get("warning", "")) is not confirmed, response


def test_a_huge_result_timeout_does_not_cancel_the_goal(manager, server):
    box: list = []
    thread = threading.Thread(
        target=lambda: box.append(
            manager.send_action_goal(
                server.name, ACTION_TYPE, {"order": 3}, wait_for_result=True, timeout_sec=1e300
            )
        ),
        daemon=True,
    )
    thread.start()
    _wait_for(lambda: server.accepted, "the goal was accepted")
    time.sleep(0.5)
    assert not box, box
    assert server.cancelled == []
    manager.cancel_action_goal(manager.node, server.name, server.accepted[0])
    thread.join(10.0)
    assert box[0]["status"] == "CANCELED", box


def test_a_cancel_that_is_never_answered_is_not_confirmed(manager):
    node = rclpy.create_node("silent_action_server")
    silent = ActionServer(node, Fibonacci, "/goal_errors_silent", lambda handle: Fibonacci.Result())
    try:
        response = manager.cancel_action_goal(
            manager.node, "/goal_errors_silent", "0" * 31 + "1", wait_timeout_sec=1.0
        )
    finally:
        silent.destroy()
        node.destroy_node()

    assert "not confirmed" in response["error"], response
    assert "may still be cancelled later" in response["error"], response
