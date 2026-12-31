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
"""Service calls end after a bounded wait and answer as MCP content.

Every name ROS accepts reaches its service (remapped once), and the first use of a type from several threads works.
"""

import json
import subprocess
import sys
import threading
from unittest.mock import patch

import pytest
import rclpy
from example_interfaces.action import Fibonacci
from mcp.types import TextContent
from rclpy.action import ActionServer
from ros_helpers import wait_for
from std_srvs.srv import Trigger

from server import ros2_manager as rm
from server import tools_ros2

TRIGGER = "std_srvs/srv/Trigger"


def _listed(manager, *names):
    wait_for(lambda: set(names) <= set(dict(manager.node.get_service_names_and_types())), f"{names} showed up")


@pytest.fixture
def silent(manager):
    """A service that can be discovered and never answers, because nobody spins its node."""
    node = rclpy.create_node("silent_servers")
    node.create_service(Trigger, "/never_replies", lambda _req, res: res)
    _listed(manager, "/never_replies")
    yield
    node.destroy_node()


def _tool(manager, name: str, service_type: str = TRIGGER, **more) -> dict:
    args = {"service_name": name, "service_type": service_type, "fields": {}, "force_call": True, **more}
    with patch.object(tools_ros2, "get_ros", lambda: manager):
        content = tools_ros2.ROS2ServiceCall().run_tool(args)
    assert isinstance(content, list) and all(isinstance(c, TextContent) for c in content), content
    return json.loads(content[0].text)


def _within(seconds: float, call):
    """The call's result, or a failure if it is still blocked after ``seconds``."""
    box: list = []
    thread = threading.Thread(target=lambda: box.append(call()), daemon=True)
    thread.start()
    thread.join(seconds)
    assert box, f"still blocked after {seconds} s"
    return box[0]


def test_a_service_that_never_replies_ends_in_a_timeout_error(manager, silent, monkeypatch):
    monkeypatch.setattr(rm, "SERVICE_CALL_TIMEOUT_SEC", 1.0)

    result = _within(8.0, lambda: manager.call_service("/never_replies", TRIGGER, {}))
    chosen = _within(8.0, lambda: _tool(manager, "/never_replies", timeout_sec=0.5))

    assert "timed out" in result["error"] and "/never_replies" in result["error"], result
    assert "within 0.5 s" in chosen["error"], chosen


@pytest.mark.parametrize("bad", [0, -1, float("nan"), float("inf")])
def test_a_service_timeout_that_is_not_a_positive_number_is_refused(manager, bad):
    result = manager.call_service("/never_replies", TRIGGER, {}, timeout_sec=bad)
    assert "timeout_sec" in result["error"], result


# --- names ----------------------------------------------------------------------------------------------


@pytest.fixture
def services(new_manager, peer):
    """A manager with remappings, and services that answer with their own name."""
    manager = new_manager(
        "-r", "/asked:=/answers", "-r", "/answers:=/elsewhere", "-r", "/gone:=/not_there", "-r", "__ns:=/robot"
    )
    names = ("/answers", "/elsewhere", "/robot/relative")
    for name in names:
        peer.node.create_service(Trigger, name, lambda _req, _res, name=name: Trigger.Response(message=name))
    _listed(manager, *names)
    return manager


@pytest.mark.parametrize(
    "asked, reached", [("/asked", "/answers"), ("/answers", "/elsewhere"), ("relative", "/robot/relative")]
)
def test_a_service_is_reached_by_every_name_ros_accepts(services, asked, reached):
    answer = _tool(services, asked)
    assert f"message='{reached}'" in answer.get("result", ""), answer


def test_a_call_that_cannot_work_says_what_was_looked_for(services):
    error = _tool(services, "/gone")["error"]
    assert "/gone" in error and "/not_there" in error, error
    assert "Invalid service name" in _tool(services, "not a name")["error"]
    assert _tool(services, "/elsewhere", service_type="no_such_pkg/srv/Nope")["error"]


# --- first use from several threads ---------------------------------------------------------------------

FIRST_USE = """
import threading, time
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
good, bad = [], []

def goal():
    out = manager.send_action_goal("/first_use", "example_interfaces/action/Fibonacci", {"order": 1})
    (good if out.get("accepted") is True else bad).append(out)

def call():
    out = manager.call_service("/first_use_service", "std_srvs/srv/Trigger", {}, timeout_sec=5.0)
    (good if "pong" in out.get("result", "") else bad).append(out)

threads = []
for target in (goal, goal, goal, call, call, call):
    threads.append(threading.Thread(target=target))
    threads[-1].start()
    time.sleep(0.1)
for thread in threads:
    thread.join()
print("GOOD" if len(good) == 6 else "BAD", bad)
"""


def test_the_first_use_of_a_type_from_several_threads(peer):
    """Generated classes load their C type support on first use, outer class first: a second thread could use a
    half loaded one. A process of its own, so that nothing is loaded yet."""

    def run(handle):
        handle.succeed()
        return Fibonacci.Result()

    server = ActionServer(peer.node, Fibonacci, "/first_use", run)
    peer.node.create_service(Trigger, "/first_use_service", lambda _req, _res: Trigger.Response(message="pong"))
    try:
        out = subprocess.run([sys.executable, "-c", FIRST_USE], capture_output=True, text=True, timeout=90)
    finally:
        server.destroy()

    assert "GOOD" in out.stdout, out.stdout[-1500:] + out.stderr[-1500:]
