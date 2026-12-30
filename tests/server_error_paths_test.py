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
"""Server paths that hung, crashed or answered in the wrong shape when something went wrong.

- a service that never replies, or an action server that never answers a goal request, must end in an
  error after a bounded wait instead of blocking the tool forever;
- a tool error must be MCP content, not a bare dict;
- ``ros2_action_subscribe_status`` must report its own error, not crash in its cleanup;
- choosing QoS for one topic must not rewrite rclpy's process-wide default profile;
- a spin that meets a publisher being destroyed (``InvalidHandle``) must be retried, within the caller's
  timeout, and must not be retried forever;
- viewer-only tools must carry their ``ui_only`` mark on the wire.

The blocking cases run on real nodes: the servers below are discoverable but never spun, so they accept no
request.
"""

import asyncio
import json
import threading
import time
from unittest.mock import patch

import pytest
import rclpy
from action_msgs.msg import GoalStatusArray  # noqa: F401  (the status tool needs it importable)
from example_interfaces.action import Fibonacci
from rclpy.action import ActionServer
from rclpy.qos import QoSDurabilityPolicy, QoSPresetProfiles, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

import server.ros2_manager as rm
from mcp.types import TextContent
from server import tools_ros2
from server.ros2_manager import ROS2Manager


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
def silent_node(manager):
    """A node other nodes can discover, which never handles anything because nobody spins it."""
    node = rclpy.create_node("silent_servers")
    yield node
    if rclpy.ok():
        node.destroy_node()


def _within(seconds: float, call):
    """The call's result, or a failure if it is still blocked after ``seconds``."""
    box: list = []
    thread = threading.Thread(target=lambda: box.append(call()), daemon=True)
    thread.start()
    thread.join(seconds)
    assert box, f"still blocked after {seconds} s"
    return box[0]


def _wait_for(condition, what: str, timeout: float = 15.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, f"never happened: {what}"
        time.sleep(0.02)


# --- bounded waits ---------------------------------------------------------------------------------


def test_a_service_that_never_replies_ends_in_a_timeout_error(manager, silent_node, monkeypatch):
    monkeypatch.setattr(rm, "SERVICE_CALL_TIMEOUT_SEC", 1.0, raising=False)
    silent_node.create_service(Trigger, "/never_replies", lambda req, res: res)
    clients_before = len(list(manager.node.clients))

    result = _within(8.0, lambda: manager.call_service("/never_replies", "std_srvs/srv/Trigger", {}))

    assert "timed out" in result["error"]
    assert "/never_replies" in result["error"]
    assert len(list(manager.node.clients)) == clients_before, "the service client was not destroyed"


def test_the_caller_can_choose_the_service_timeout(manager, silent_node):
    silent_node.create_service(Trigger, "/never_replies_2", lambda req, res: res)
    _wait_for(
        lambda: any(n == "/never_replies_2" for n, _ in manager.node.get_service_names_and_types()),
        "service discovery",
    )
    args = {
        "service_name": "/never_replies_2",
        "service_type": "std_srvs/srv/Trigger",
        "fields": {},
        "force_call": True,
        "timeout_sec": 0.5,
    }
    with patch.object(tools_ros2, "get_ros", lambda: manager):
        content = _within(8.0, lambda: tools_ros2.ROS2ServiceCall().run_tool(args))
    assert "timed out" in json.loads(content[0].text)["error"]


@pytest.mark.parametrize("bad", [0, -1, float("nan"), float("inf")])
def test_a_service_timeout_that_is_not_a_positive_number_is_refused(manager, silent_node, bad):
    silent_node.create_service(Trigger, "/never_replies_3", lambda req, res: res)
    result = _within(
        8.0, lambda: manager.call_service("/never_replies_3", "std_srvs/srv/Trigger", {}, timeout_sec=bad)
    )
    assert "timeout_sec" in result["error"]


def test_a_service_that_replies_still_returns_its_result(manager):
    node = rclpy.create_node("replying_server")

    def reply(_req, res):
        res.success, res.message = True, "pong"
        return res

    node.create_service(Trigger, "/replies", reply)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.05)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        result = _within(8.0, lambda: manager.call_service("/replies", "std_srvs/srv/Trigger", {}))
    finally:
        stop.set()
        thread.join(2.0)
    assert "pong" in result["result"]


def test_an_unanswered_action_goal_ends_in_an_error_that_names_the_goal(manager, silent_node, monkeypatch):
    monkeypatch.setattr(rm, "GOAL_RESPONSE_TIMEOUT_SEC", 1.0, raising=False)
    server = ActionServer(silent_node, Fibonacci, "/never_accepts", lambda handle: Fibonacci.Result())
    try:
        result = _within(
            8.0,
            lambda: manager.send_action_goal(
                "/never_accepts", "example_interfaces/action/Fibonacci", {"order": 3}
            ),
        )
    finally:
        server.destroy()
    assert "timed out" in result["error"]
    # The robot may still accept the goal later: the caller needs its id to cancel it.
    assert len(result["goal_id"]) == 32
    int(result["goal_id"], 16)
    assert result.get("accepted") is not True


# --- errors in the right shape ---------------------------------------------------------------------


def _service_call_error(manager, **overrides) -> str:
    args = {"service_name": "/nope", "service_type": "std_srvs/srv/Trigger", "fields": {}, **overrides}
    with patch.object(tools_ros2, "get_ros", lambda: manager):
        content = tools_ros2.ROS2ServiceCall().run_tool(args)
    assert isinstance(content, list) and all(isinstance(c, TextContent) for c in content), content
    return json.loads(content[0].text)["error"]


def test_calling_an_unknown_service_returns_mcp_content(manager):
    assert "/nope" in _service_call_error(manager)


def test_an_unknown_service_type_returns_mcp_content(manager, silent_node):
    silent_node.create_service(Trigger, "/known", lambda req, res: res)
    _wait_for(
        lambda: any(n == "/known" for n, _ in manager.node.get_service_names_and_types()), "service discovery"
    )
    assert _service_call_error(manager, service_name="/known", service_type="no_such_pkg/srv/Nope")


def test_action_status_without_a_name_reports_that(manager):
    assert manager.action_subscribe_status("") == {"error": "action_name is required"}


def test_action_status_reports_a_failure_before_the_subscription(manager):
    with patch.object(manager, "get_qos_profile_for_topic", side_effect=RuntimeError("no qos today")):
        assert manager.action_subscribe_status("/fibonacci") == {"error": "no qos today"}


# --- QoS -------------------------------------------------------------------------------------------


def test_choosing_qos_for_a_topic_leaves_the_default_profile_alone(manager):
    default = QoSPresetProfiles.SYSTEM_DEFAULT.value
    before = (default.reliability, default.durability, default.depth, default.history)
    qos = QoSProfile(
        depth=5, reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
    )
    other = rclpy.create_node("best_effort_publisher")
    other.create_publisher(String, "/qos_source", qos)
    _wait_for(lambda: manager.node.get_publishers_info_by_topic("/qos_source"), "publisher discovery")
    try:
        chosen = manager.get_qos_profile_for_topic(manager.node, "/qos_source")
        after = (default.reliability, default.durability, default.depth, default.history)
    finally:
        default.reliability, default.durability = before[0], before[1]
    assert chosen.reliability == QoSReliabilityPolicy.BEST_EFFORT
    assert chosen.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
    assert after == before


def test_the_profile_for_a_topic_without_publishers_is_a_copy(manager):
    assert (
        manager.get_qos_profile_for_topic(manager.node, "/nobody_here")
        is not QoSPresetProfiles.SYSTEM_DEFAULT.value
    )


# --- a spin that meets a publisher being destroyed ---------------------------------------------------


def _invalid_handle():
    from rclpy.exceptions import InvalidHandle

    return InvalidHandle("cannot use Destroyable because destruction was requested")


def test_a_single_spin_survives_one_invalid_handle(manager):
    with patch.object(rm.rclpy, "spin_once", side_effect=[_invalid_handle(), None]) as spin:
        manager._spin_shared_node_once(0.1)
    assert spin.call_count == 2


def test_waiting_for_a_future_survives_an_invalid_handle_within_the_same_timeout(manager):
    timeouts = []

    def spin(_node, _future, *args, timeout_sec=None, **kwargs):
        timeouts.append(timeout_sec)
        if len(timeouts) == 1:
            time.sleep(0.3)
            raise _invalid_handle()

    with patch.object(rm.rclpy, "spin_until_future_complete", side_effect=spin):
        manager._spin_shared_node_until_future_complete(rclpy.task.Future(), timeout_sec=1.0)
    assert len(timeouts) == 2
    assert timeouts[1] <= 0.75, f"the retry got a fresh timeout: {timeouts}"


def test_a_handle_that_stays_invalid_is_reported_not_retried_forever(manager):
    from rclpy.exceptions import InvalidHandle

    def call():
        try:
            manager._spin_shared_node_once(0.01)
        except InvalidHandle:
            return "raised"
        return "swallowed"

    with patch.object(rm.rclpy, "spin_once", side_effect=lambda *a, **k: (_ for _ in ()).throw(_invalid_handle())):
        assert _within(5.0, call) == "raised"


# --- viewer-only tools ------------------------------------------------------------------------------


def test_viewer_only_tools_are_marked_on_the_wire():
    from server import server as srv

    tools = {t.name: t.model_dump(by_alias=True, exclude_none=True) for t in asyncio.run(srv.list_tools())}
    marked = {name for name, tool in tools.items() if (tool.get("_meta") or {}).get("ui_only") is True}
    assert marked == {
        "ros2_viewer_config",
        "ros2_stream_start",
        "ros2_stream_next",
        "ros2_stream_next_image",
        "ros2_stream_stop",
    }
