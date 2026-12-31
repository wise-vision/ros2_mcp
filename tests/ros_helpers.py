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
"""ROS helpers for the tests that use real nodes. The fixtures are in conftest.py."""

import asyncio
import threading
import time
from concurrent.futures import Future

import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor


def wait_for(condition, what: str, timeout: float = 15.0) -> None:
    """Block until ``condition()`` holds; fail the test instead of hanging when it never does."""
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, f"never happened within {timeout:g} s: {what}"
        time.sleep(0.01)


def within(seconds: float, call):
    """The call's result (or exception), or a failure if it is still blocked after ``seconds``."""
    future: Future = Future()

    def run():
        try:
            future.set_result(call())
        except BaseException as e:
            future.set_exception(e)

    threading.Thread(target=run, daemon=True).start()
    return future.result(seconds)


class Listener:
    """A subscriber in this process, spun by the test. ``received`` is what was really on the topic."""

    def __init__(self, msg_type, topic: str, qos=100):
        self.node = rclpy.create_node("test_listener")
        self.received: list = []
        self.node.create_subscription(msg_type, topic, lambda m: self.received.append(m.data), qos)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)

    async def pump(self, seconds: float, until=lambda: False) -> None:
        """Receive for ``seconds``, or until ``until()`` holds."""
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            self._executor.spin_once(timeout_sec=0)
            await asyncio.sleep(0.005)

    def close(self) -> None:
        self._executor.shutdown()
        self.node.destroy_node()


class Peer:
    """Another ROS participant, like a robot: its own context, no ROS arguments, spinning in a thread."""

    def __init__(self):
        self.context = rclpy.Context()
        rclpy.init(context=self.context, args=[])
        self.node = rclpy.create_node("test_peer", context=self.context, use_global_arguments=False)
        self._executor = MultiThreadedExecutor(num_threads=4, context=self.context)
        self._executor.add_node(self.node)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        while not self._stop.is_set():
            self._executor.spin_once(timeout_sec=0.02)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(3.0)
        self._executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
