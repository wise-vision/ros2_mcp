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

import subprocess
import sys
import threading
import time

import pytest
import rclpy
from example_interfaces.action import Fibonacci
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.action.client import ClientGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger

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

    def __init__(self, name: str, cancel: CancelResponse, context=None):
        self.name = name
        self.accepted: list[str] = []
        self.cancelled: list[str] = []
        self._stop = threading.Event()
        self._node = rclpy.create_node("goal_errors_server", context=context, use_global_arguments=context is None)
        self._server = ActionServer(
            self._node,
            Fibonacci,
            name,
            self._execute,
            callback_group=ReentrantCallbackGroup(),
            cancel_callback=lambda _goal: cancel,
        )
        self._executor = MultiThreadedExecutor(num_threads=4, context=context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _execute(self, handle):
        goal_id = bytes(handle.goal_id.uuid).hex()
        self.accepted.append(goal_id)
        deadline = time.monotonic() + 20.0
        while not (handle.is_cancel_requested or self._stop.is_set() or time.monotonic() > deadline):
            handle.publish_feedback(Fibonacci.Feedback(sequence=[0, 1]))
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
        time.sleep(0.3)  # it breaks while waiting: a client that is gone at once may take the request with it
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


# --- remapped actions ------------------------------------------------------------------------------


REMAPPINGS = {
    "one": ["-r", "/aliased:=/goal_errors_real"],
    # A name is remapped once. Whoever does it twice ends up on "/elsewhere", or back on "/aliased".
    "chained": ["-r", "/aliased:=/goal_errors_real", "-r", "/goal_errors_real:=/elsewhere"],
    "swapped": ["-r", "/aliased:=/goal_errors_real", "-r", "/goal_errors_real:=/aliased"],
}


@pytest.fixture(params=REMAPPINGS)
def remapped(request):
    """The server started with remappings. Action clients follow them from Iron on, but not on Humble; a plain client
    or subscription on "/aliased/_action/..." never does. Nothing may depend on what the environment claims."""
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=["--ros-args", *REMAPPINGS[request.param]])
    m = ROS2Manager()
    m._discovery_warmed_up = True
    # The robot is another process: it has its own arguments.
    context = rclpy.Context()
    rclpy.init(context=context, args=[])
    action = _Server("/goal_errors_real", CancelResponse.ACCEPT, context=context)
    yield m, action
    action.close()
    rclpy.shutdown(context=context)
    rclpy.shutdown()


@pytest.fixture(params=[None, "humble", "jazzy"], ids=["ROS_DISTRO unset", "ROS_DISTRO=humble", "ROS_DISTRO=jazzy"])
def claimed_distro(request, monkeypatch):
    if request.param is None:
        monkeypatch.delenv("ROS_DISTRO", raising=False)
    else:
        monkeypatch.setenv("ROS_DISTRO", request.param)


def test_a_result_timeout_cancels_a_remapped_goal(remapped, claimed_distro):
    manager, action = remapped
    response = manager.send_action_goal("/aliased", ACTION_TYPE, {"order": 3}, wait_for_result=True, timeout_sec=0.5)
    assert response["cancel_confirmed"] is True, response
    _wait_for(lambda: action.cancelled == [response["goal_id"]], "the server cancelled the goal")


def test_the_other_action_tools_follow_the_remapping_too(remapped):
    manager, action = remapped
    goal_id = manager.send_action_goal("/aliased", ACTION_TYPE, {"order": 3})["goal_id"]
    frames = manager.action_subscribe_status("/aliased", duration_sec=3.0, max_messages=1)["frames"]
    assert goal_id in {st["goal_id"] for frame in frames for st in frame["statuses"]}, frames
    feedback = manager.action_subscribe_feedback("/aliased", ACTION_TYPE, duration_sec=5.0, max_messages=1)
    assert [m["goal_id"] for m in feedback["messages"]] == [goal_id], feedback
    cancel = manager.cancel_action_goal(manager.node, "/aliased", goal_id)
    assert cancel.get("return_code") == 0, cancel
    result = manager.action_request_result("/aliased", ACTION_TYPE, goal_id, timeout_sec=5.0)
    assert result.get("status") == "CANCELED", result


def test_a_service_call_follows_the_remapping_once():
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=["--ros-args", "-r", "/asked:=/answers", "-r", "/answers:=/elsewhere", "-r", "__ns:=/robot"])
    context = rclpy.Context()
    rclpy.init(context=context, args=[])
    node = rclpy.create_node("answering", context=context, use_global_arguments=False)
    node.create_service(Trigger, "/answers", lambda _req, res: Trigger.Response(success=True, message="pong"))
    node.create_service(Trigger, "/robot/relative", lambda _req, res: Trigger.Response(success=True, message="pong"))
    executor = MultiThreadedExecutor(num_threads=2, context=context)
    executor.add_node(node)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.05)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        manager = ROS2Manager()
        for name in ("/asked", "relative"):
            answer = manager.call_service(name, "std_srvs/srv/Trigger", {}, timeout_sec=5.0)
            assert "pong" in answer.get("result", ""), (name, answer)
    finally:
        stop.set()
        thread.join(3.0)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
        rclpy.shutdown()


def test_a_remapped_simulation_clock_reaches_the_feedback():
    from builtin_interfaces.msg import Time
    from rosgraph_msgs.msg import Clock

    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true", "-r", "/clock:=/sim/clock"])
    context = rclpy.Context()
    rclpy.init(context=context, args=[])
    action = _Server("/goal_errors_real", CancelResponse.ACCEPT, context=context)
    clock = action._node.create_publisher(Clock, "/sim/clock", 10)
    timer = action._node.create_timer(0.02, lambda: clock.publish(Clock(clock=Time(sec=12345))))
    try:
        manager = ROS2Manager()
        goal_id = manager.send_action_goal(action.name, ACTION_TYPE, {"order": 3})["goal_id"]
        feedback = manager.action_subscribe_feedback(action.name, ACTION_TYPE, duration_sec=3.0, max_messages=1000)
        assert feedback["messages"][-1]["recv_stamp"]["sec"] == 12345, feedback["messages"][-1]
        manager.cancel_action_goal(manager.node, action.name, goal_id)
    finally:
        timer.cancel()
        action.close()
        rclpy.shutdown(context=context)
        rclpy.shutdown()


# --- waits that cannot work, results that are none ---------------------------------------------------


@pytest.mark.parametrize("bad", [-1.0, 0.0, float("nan"), float("inf")])
def test_a_wait_that_is_not_a_positive_number_is_refused_before_anything_is_sent(manager, server, bad):
    """rclpy waits forever on a negative timeout, and fails on NaN only after the goal has been accepted."""
    box: dict = {}

    def calls():
        box["send"] = manager.send_action_goal(
            server.name, ACTION_TYPE, {"order": 3}, wait_for_result=True, timeout_sec=bad
        )
        box["cancel"] = manager.cancel_action_goal(manager.node, server.name, "0" * 32, wait_timeout_sec=bad)
        box["result"] = manager.action_request_result(server.name, ACTION_TYPE, "0" * 32, timeout_sec=bad)

    thread = threading.Thread(target=calls, daemon=True)
    thread.start()
    thread.join(8.0)
    assert set(box) == {"send", "cancel", "result"}, f"a call hangs after {list(box)}"
    assert all("positive finite number" in answer.get("error", "") for answer in box.values()), box
    assert server.accepted == []


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), None, True])
def test_no_action_tool_can_be_told_to_listen_forever(manager, bad):
    box: dict = {}

    def calls():
        box["status"] = manager.action_subscribe_status("/nothing", duration_sec=bad)
        box["feedback"] = manager.action_subscribe_feedback("/nothing", ACTION_TYPE, duration_sec=bad)
        box["result"] = manager.action_request_result("/nothing", ACTION_TYPE, "0" * 32, wait_for_service_sec=bad)

    thread = threading.Thread(target=calls, daemon=True)
    thread.start()
    thread.join(6.0)
    assert set(box) == {"status", "feedback", "result"}, f"a call hangs after {list(box)}"
    assert all("finite number" in answer.get("error", "") for answer in box.values()), box


def test_an_empty_result_is_an_error_and_cancels_the_goal(manager, server, monkeypatch):
    def nothing(self):
        future = rclpy.task.Future()
        future.set_result(None)
        return future

    monkeypatch.setattr(ClientGoalHandle, "get_result_async", nothing)
    response = manager.send_action_goal(server.name, ACTION_TYPE, {"order": 3}, wait_for_result=True)
    assert "may be running" in response.get("error", ""), response
    assert response["cancel_confirmed"] is True, response


# --- first use from several threads -------------------------------------------------------------------

FIRST_USE_PEER = """
import rclpy
from rclpy.action import ActionServer
from example_interfaces.action import Fibonacci
from std_srvs.srv import Trigger
rclpy.init()
node = rclpy.create_node("first_use_peer")

def run(handle):
    handle.succeed()
    return Fibonacci.Result()

def reply(_req, res):
    res.message = "pong"
    return res

server = ActionServer(node, Fibonacci, "/first_use", run)
node.create_service(Trigger, "/first_use_service", reply)
rclpy.spin(node)
"""

FIRST_USE = """
import sys, threading, time
import rclpy
from example_interfaces.action import _fibonacci
from std_srvs.srv import _trigger
from server.ros2_manager import ROS2Manager

def slow_down(metaclass):  # makes the gap in the generated code wide enough to hit it every time
    load = metaclass.__import_type_support__
    def slow(cls):
        time.sleep(0.5)
        load()
    metaclass.__import_type_support__ = classmethod(slow)

slow_down(_fibonacci.Metaclass_Fibonacci_SendGoal)
slow_down(_trigger.Metaclass_Trigger_Request)
rclpy.init()
manager = ROS2Manager()
deadline = time.monotonic() + 20
while "/first_use_service" not in dict(manager.node.get_service_names_and_types()):
    assert time.monotonic() < deadline
    time.sleep(0.05)
bad = []

def goal():
    out = manager.send_action_goal("/first_use", "example_interfaces/action/Fibonacci", {"order": 1})
    if out.get("accepted") is not True:
        bad.append(out)

def call():
    out = manager.call_service("/first_use_service", "std_srvs/srv/Trigger", {}, timeout_sec=5.0)
    if "pong" not in out.get("result", ""):
        bad.append(out)

threads = []
for target in (goal, goal, goal, call, call, call):
    threads.append(threading.Thread(target=target))
    threads[-1].start()
    time.sleep(0.1)
for thread in threads:
    thread.join()
print("BAD" if bad else "GOOD", bad)
"""


def test_the_first_use_of_a_type_from_several_threads():
    """Generated classes load their C type support on first use, outer class first: a second thread could use a half
    loaded one, and the error then claimed that a goal was sent."""
    peer = subprocess.Popen([sys.executable, "-c", FIRST_USE_PEER])
    try:
        out = subprocess.run([sys.executable, "-c", FIRST_USE], capture_output=True, text=True, timeout=90)
    finally:
        peer.kill()
        peer.wait()
    assert "GOOD" in out.stdout, out.stdout[-1500:] + out.stderr[-1500:]
