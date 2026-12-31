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
"""The first tool call of a fresh server waits until it sees the whole ROS graph, without freezing the server."""

import asyncio
import json
import pathlib
import threading
import time
from types import SimpleNamespace

import pytest
from ros_helpers import wait_for
from std_msgs.msg import Float64

from server import ros2_manager as rm
from server import server as srv
from server import tools_ros2

SETTINGS = ("WARMUP", "TIMEOUT_SEC", "STABLE_SEC", "POLL_SEC", "DELAY_SEC")


@pytest.fixture
def warm_up(manager, monkeypatch):
    """``warm_up(graph)``: the virtual seconds the wait takes; ``graph(now)`` is the set of topics at that time."""
    for name in SETTINGS:
        monkeypatch.delenv(f"MCP_ROS_DISCOVERY_{name}", raising=False)
    monkeypatch.setenv("MCP_ROS_DISCOVERY_WARMUP", "true")
    now = [0.0]

    def sleep(seconds):
        now[0] += seconds
        assert now[0] < 60, "the wait never ends"

    monkeypatch.setattr(rm, "time", SimpleNamespace(monotonic=lambda: now[0], sleep=sleep))

    def run(graph=lambda now: ()):
        manager._discovery_warmed_up = False
        monkeypatch.setattr(manager, "_graph_snapshot", lambda: (graph(now[0]), ()))
        start = now[0]
        manager.warm_up_discovery()
        return now[0] - start

    return run


def test_a_participant_that_shows_up_after_a_quiet_second_is_waited_for(warm_up, manager):
    took = warm_up(lambda now: ("/cmd_vel", "/late") if now >= 3.0 else ("/cmd_vel",))
    assert 3.9 <= took <= 4.2, "the minimum wait, then a second without a change"
    assert manager.warm_up_discovery() == {"status": "already_warmed"}, "only the first call waits"


@pytest.mark.parametrize("name,value", [("TIMEOUT_SEC", "0.3"), ("DELAY_SEC", "0"), ("WARMUP", "false")])
def test_a_user_can_still_choose_a_shorter_wait(warm_up, monkeypatch, name, value):
    monkeypatch.setenv(f"MCP_ROS_DISCOVERY_{name}", value)
    assert warm_up() < 2.0


@pytest.mark.parametrize("value", ["nan", "inf", "-inf"])
def test_a_setting_that_is_not_finite_falls_back_to_the_default(warm_up, monkeypatch, value):
    for name in SETTINGS[1:]:
        monkeypatch.setenv(f"MCP_ROS_DISCOVERY_{name}", value)
    assert 3.4 <= warm_up() <= 3.7


def test_the_registry_entry_does_not_switch_the_minimum_off(warm_up, monkeypatch):
    """Clients pass the values in server.json as environment variables."""
    server = json.loads((pathlib.Path(__file__).resolve().parents[1] / "server.json").read_text())
    values = {v["name"]: v["value"] for p in server["packages"] for v in p["environmentVariables"] if "value" in v}
    for name in SETTINGS:
        if f"MCP_ROS_DISCOVERY_{name}" in values:
            monkeypatch.setenv(f"MCP_ROS_DISCOVERY_{name}", values[f"MCP_ROS_DISCOVERY_{name}"])
    assert warm_up() >= 3.4

    monkeypatch.setenv("MCP_ROS_DISCOVERY_TIMEOUT_SEC", "1.0")  # a user who lowers only the maximum gets it
    assert warm_up() < 1.5


def test_the_wait_of_a_first_publish_does_not_freeze_the_server(start_ros, peer, monkeypatch):
    for name, value in (("WARMUP", "true"), ("TIMEOUT_SEC", "8"), ("DELAY_SEC", "0"), ("STABLE_SEC", "0.2")):
        monkeypatch.setenv(f"MCP_ROS_DISCOVERY_{name}", value)
    start_ros()
    monkeypatch.setattr(tools_ros2, "_ros_instance", None)
    received = []
    peer.node.create_subscription(Float64, "/first_call", lambda m: received.append(m.data), 10)
    release = threading.Event()

    def graph(manager):
        """Keeps changing, so the wait goes on, until the test releases it."""
        ready = release.is_set() and manager.node.count_subscribers("/first_call")
        return (() if ready else (time.monotonic(),)), ()

    monkeypatch.setattr(rm.ROS2Manager, "_graph_snapshot", graph)

    async def scenario():
        calls = []
        for value in (1.0, 2.0, 3.0, 0.0):  # sent during the wait: they must go out in this order, the stop last
            args = {"topic_name": "/first_call", "message_type": "std_msgs/msg/Float64", "data": {"data": value}}
            calls.append(asyncio.create_task(srv.call_tool("ros2_topic_publish", args)))
            await asyncio.sleep(0.05)
        assert not any(call.done() for call in calls), "the event loop stood still during the wait"
        release.set()
        return await asyncio.wait_for(asyncio.gather(*calls), 20.0)

    answers = asyncio.run(scenario())
    assert all(json.loads(answer[0].text)["status"] == "published" for answer in answers)
    wait_for(lambda: len(received) == 4, "all four messages arrived")
    assert received == [1.0, 2.0, 3.0, 0.0]
