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
"""The first tool call of a fresh server must not act on half a ROS graph.

Measured with a robot that has two subscribers on /cmd_vel: 5 of 29 fresh servers knew only one of them when the
warm-up ended (after 1.1 to 1.8 s, the graph had been quiet for a second), and 2 of those lost their first message,
which could be a stop. No start that had waited longer missed one. Fast DDS repeats its announcements every 3 s.
"""

import json
import pathlib
import time

import pytest
import rclpy

from server.ros2_manager import ROS2Manager

SETTINGS = ("WARMUP", "TIMEOUT_SEC", "STABLE_SEC", "POLL_SEC", "DELAY_SEC")


@pytest.fixture
def manager(monkeypatch):
    for name in SETTINGS:
        monkeypatch.delenv(f"MCP_ROS_DISCOVERY_{name}", raising=False)
    monkeypatch.setenv("MCP_ROS_DISCOVERY_WARMUP", "true")
    if not rclpy.ok():
        rclpy.init()
    yield ROS2Manager()
    rclpy.shutdown()


def _warm_up(manager) -> float:
    start = time.monotonic()
    manager.warm_up_discovery()
    return time.monotonic() - start


def test_a_participant_that_shows_up_after_a_quiet_second_is_waited_for(manager, monkeypatch):
    start = time.monotonic()

    def graph():
        late = ("/cmd_vel_late",) if time.monotonic() - start > 2.5 else ()
        return (("/cmd_vel",) + late, ())

    monkeypatch.setattr(manager, "_graph_snapshot", graph)
    assert 3.4 <= _warm_up(manager) <= 5.5
    assert _warm_up(manager) < 0.05, "only the first call waits"


@pytest.mark.parametrize("name,value", [("TIMEOUT_SEC", "0.3"), ("DELAY_SEC", "0"), ("WARMUP", "false")])
def test_a_user_can_still_choose_a_shorter_wait(manager, monkeypatch, name, value):
    monkeypatch.setenv(f"MCP_ROS_DISCOVERY_{name}", value)
    monkeypatch.setattr(manager, "_graph_snapshot", lambda: ((), ()))
    assert _warm_up(manager) < 2.0


def test_the_registry_entry_does_not_switch_the_minimum_off(manager, monkeypatch):
    """Clients pass the values in server.json as environment variables."""
    server = json.loads((pathlib.Path(__file__).resolve().parents[1] / "server.json").read_text())
    values = {v["name"]: v["value"] for p in server["packages"] for v in p["environmentVariables"] if "value" in v}
    for name in SETTINGS:
        if f"MCP_ROS_DISCOVERY_{name}" in values:
            monkeypatch.setenv(f"MCP_ROS_DISCOVERY_{name}", values[f"MCP_ROS_DISCOVERY_{name}"])
    monkeypatch.setattr(manager, "_graph_snapshot", lambda: ((), ()))
    assert _warm_up(manager) >= 3.4

    # A user who lowers only the maximum gets it.
    monkeypatch.setenv("MCP_ROS_DISCOVERY_TIMEOUT_SEC", "1.0")
    other = ROS2Manager()
    monkeypatch.setattr(other, "_graph_snapshot", lambda: ((), ()))
    assert _warm_up(other) < 1.5
