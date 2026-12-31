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
"""Fixtures shared by the tests that use real nodes."""

import pytest
import rclpy
from ros_helpers import Peer

from server.ros2_manager import ROS2Manager


@pytest.fixture
def start_ros():
    """``start_ros("-r", "/a:=/b")`` starts ROS like the server does, with these ROS arguments."""

    def start(*ros_args: str) -> None:
        if rclpy.ok():
            rclpy.shutdown()
        rclpy.init(args=["--ros-args", *ros_args] if ros_args else [])

    yield start
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def new_manager(start_ros):
    """``new_manager(*ros_args)``: ROS started with these arguments, and a manager that skips the discovery wait."""

    def create(*ros_args: str) -> ROS2Manager:
        start_ros(*ros_args)
        manager = ROS2Manager()
        manager._discovery_warmed_up = True
        return manager

    return create


@pytest.fixture
def manager(new_manager):
    return new_manager()


@pytest.fixture
def peer():
    peer = Peer()
    yield peer
    peer.close()
