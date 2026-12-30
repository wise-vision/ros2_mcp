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
