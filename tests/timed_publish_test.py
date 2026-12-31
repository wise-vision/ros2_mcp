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
"""The timed publish loop: never faster than asked, stoppable at once, bounded. Virtual clock, mostly without ROS."""

import asyncio
import math
import threading
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import MagicMock, patch

import pytest

from server import timed_publish as tp
from server.ros2_manager_extended import ExtendedROS2Manager
from server.toolhandler import ToolHandler, execute_tool_handler
from server.tools_ros2 import ROS2TopicPublish
from server.tools_ros2_extended import PublishMultipleTopicsTool

EPS = 1e-9


def run_loop(frequency, duration, wake=lambda request, n: request, on_sleep=None, **loop_args):
    """Run the loop on a virtual clock; ``wake(request, n)`` is how far the n-th sleep moves it.
    Returns (outcome, publish times, number of sleeps, time the loop ended)."""
    origin = 1000.0
    now = [origin]
    times, sleeps, reads = [], [], []

    def clock():
        reads.append(1)
        assert len(reads) < 5000, "the loop spins"
        return now[0]

    async def sleep(seconds):
        sleeps.append(seconds)
        if on_sleep is not None:
            on_sleep(len(sleeps))
        now[0] += wake(seconds, len(sleeps))

    # Without the module's clock: a blocking time.sleep in the loop fails at once instead of really sleeping.
    with patch.object(tp, "time", None):
        outcome = asyncio.run(
            tp.run_timed_publish_loop(
                lambda: times.append(now[0] - origin),
                frequency=frequency,
                duration=duration,
                clock=clock,
                sleep=sleep,
                **loop_args,
            )
        )
    assert outcome["published_count"] == len(times)
    return outcome, times, len(sleeps), now[0] - origin


def gaps(times):
    return [later - earlier for earlier, later in zip(times, times[1:])]


@pytest.mark.parametrize("frequency,duration", [(100.0, 0.3), (3.0, 1.0), (2.0, 1.2), (0.001, 300.0)])
def test_one_publish_per_interval_until_the_deadline(frequency, duration):
    """The last case: an interval longer than the duration must not outlive it."""
    outcome, times, _, ended = run_loop(frequency, duration)
    assert times == pytest.approx([i / frequency for i in range(math.ceil(duration * frequency - EPS))], abs=1e-6)
    assert ended == pytest.approx(duration)
    assert outcome["stopped_by"] is None


def whole_milliseconds(request, _n):
    """uvloop: under 0.5 ms returns at once, otherwise the request rounded down to milliseconds."""
    return 0.0 if request < 0.0005 else math.floor(request * 1000 + EPS) / 1000


@pytest.mark.parametrize(
    "wake,frequency,duration",
    [
        (whole_milliseconds, 100.0, 0.3),
        (whole_milliseconds, 1000.0, 0.05),  # the tolerance is half an interval here, not 1 ms
        (lambda request, n: max(0.0, request - 0.0007), 100.0, 0.3),  # early publishes must not add up
        (lambda request, n: 0.0 if n <= 50 else request, 10.0, 1.0),  # a timer that does not move the clock
        (whole_milliseconds, 0.5, 1.2005),  # woken early within one tick of the deadline
    ],
    ids=["uvloop", "uvloop_at_the_cap", "always_early", "broken_timer", "early_at_the_deadline"],
)
def test_an_early_wake_never_publishes_faster_than_asked(wake, frequency, duration):
    _, times, sleeps, ended = run_loop(frequency, duration, wake)
    interval = 1.0 / frequency
    assert min(gaps(times), default=interval) >= interval - min(0.001, interval / 2) - EPS
    assert math.floor(duration * frequency) - 1 <= len(times) <= math.floor(duration * frequency) + 1
    assert sleeps <= 3 * len(times) + 53, "busy waiting"
    assert ended <= duration + EPS


@pytest.mark.parametrize(
    "wake,frequency,duration,tolerance",
    [
        (lambda request, n: request + 0.15, 10.0, 1.0, 0.0),
        (lambda request, n: request + (0.2 if n == 1 else 0.0), 100.0, 0.5, 0.0),  # one stall of 20 intervals
        (lambda request, n: max(0.0, request - 0.0007) if n % 2 else request + 0.03, 100.0, 0.3, 0.001),
    ],
    ids=["every_wake_late", "one_stall", "early_and_late"],
)
def test_a_late_wake_is_never_followed_by_a_burst(wake, frequency, duration, tolerance):
    _, times, _, _ = run_loop(frequency, duration, wake)
    assert len(times) >= 3
    assert min(gaps(times)) >= 1.0 / frequency - tolerance - EPS, gaps(times)
    assert times[-1] < duration


def test_nothing_is_published_after_the_stop_flag_is_set():
    stop = tp.StopSignal()
    outcome, times, sleeps, _ = run_loop(10.0, 5.0, on_sleep=lambda n: n == 4 and stop.stop("x"), stop_signal=stop)
    assert outcome["stopped_by"] == "x"
    assert (len(times), sleeps) == (4, 4)


def test_nothing_can_run_between_the_stop_check_and_the_publish():
    """A stopper scheduled right after the check runs after the publish, so its stop message is the last one.
    An ``await`` between the check and the publish would let it in first."""
    records, checks = [], []
    stop = tp.StopSignal()

    def stopper():
        stop.stop("x")
        records.append("STOP")

    def context_ok():
        checks.append(1)
        if len(checks) == 3:
            asyncio.get_running_loop().call_soon(stopper)
        return True

    now = [0.0]

    async def sleep(seconds):
        await asyncio.sleep(0)  # a real wait yields to the loop
        now[0] += seconds

    asyncio.run(
        tp.run_timed_publish_loop(
            lambda: records.append("move"),
            frequency=1.0,
            duration=50.0,
            clock=lambda: now[0],
            sleep=sleep,
            context_ok=context_ok,
            stop_signal=stop,
        )
    )
    assert records == ["move", "move", "move", "STOP"]


def test_the_loop_ends_when_ros_is_gone():
    answers = iter([True, True, True])
    _, times, _, ended = run_loop(10.0, 30.0, context_ok=lambda: next(answers, False))
    assert len(times) == 3
    assert ended < 1.0


def test_a_stop_wakes_a_slow_loop():
    async def scenario():
        registry = tp.TimedPublishRegistry()
        task = asyncio.create_task(
            tp.run_registered_timed_publish(registry, "/t", lambda: None, frequency=0.01, duration=5.0)
        )
        await asyncio.sleep(0.05)  # in its 100 s wait
        assert registry.cancel("/t") is True
        outcome = await asyncio.wait_for(task, 1.0)
        assert outcome["stopped_by"] == "cancel_active_publish"
        assert registry._signals == {}

    asyncio.run(scenario())


def test_a_real_uvloop_never_bursts():
    uvloop = pytest.importorskip("uvloop")
    for _ in range(5):
        loop = uvloop.new_event_loop()
        try:
            outcome = loop.run_until_complete(
                tp.run_timed_publish_loop(lambda: None, frequency=100.0, duration=0.3)
            )
        finally:
            loop.close()
        assert outcome["published_count"] <= 31


@pytest.mark.parametrize(
    "frequency,duration,named",
    [
        (10.0, 301.0, "300"),
        (1000.5, 1.0, "1000"),
        (10.0, 0.0, "Duration"),
        (0.0, 1.0, "Frequency"),
        (-1.0, 1.0, "Frequency"),
        ("10", 1.0, "Frequency"),
        (True, 1.0, "Frequency"),
        (float("nan"), 1.0, "Frequency"),
        (10.0, float("nan"), "Duration"),
        (10.0, float("inf"), "Duration"),
        (10.0, "5", "Duration"),
    ],
)
def test_unusable_timing_is_refused(frequency, duration, named):
    assert named in tp.validate_timed_publish_args(frequency, duration)


@pytest.mark.parametrize("frequency,duration", [(1000.0, 300.0), (None, None), (10.0, None), (None, 5.0)])
def test_timing_within_the_limits_or_a_single_publish_is_accepted(frequency, duration):
    assert tp.validate_timed_publish_args(frequency, duration) is None


@pytest.mark.parametrize("frequency,duration", [(10.0, 301.0), (1_000_000.0, 0.5)], ids=["too_long", "too_fast"])
def test_both_publish_tools_refuse_a_request_over_a_limit(manager, monkeypatch, frequency, duration):
    create = MagicMock()
    monkeypatch.setattr(manager.node, "create_publisher", create)
    config = {"topic_name": "/limits", "message_type": "std_msgs/msg/String", "data": {"data": "x"}}
    timing = {"frequency": frequency, "duration": duration}

    async def both():
        one = await manager.publish_to_topic(**config, **timing)
        several = await ExtendedROS2Manager(manager).publish_multiple_topics([{**config, **timing}])
        return one, several

    one, several = asyncio.run(asyncio.wait_for(both(), 5.0))
    assert "must be at most" in one["error"]
    assert several["/limits"].startswith("Invalid config")
    create.assert_not_called()


def test_both_publish_tools_advertise_the_duration_limit():
    one = ROS2TopicPublish().get_tool_description().inputSchema["properties"]
    several = PublishMultipleTopicsTool().get_tool_description().inputSchema["properties"]["topics"]["items"]
    assert one["duration"]["maximum"] == several["properties"]["duration"]["maximum"] == 300.0


def test_a_stop_completes_while_every_worker_is_blocked():
    """A publish runs on the event loop, everything that blocks runs in a worker."""
    release = threading.Event()

    class Publish(ToolHandler):
        async def run_tool_async(self, args):
            return ["stopped"]

    class Blocking(ToolHandler):
        def run_tool(self, args):
            release.wait(6.0)
            return ["done"]

    async def scenario():
        asyncio.get_running_loop().set_default_executor(ThreadPoolExecutor(max_workers=2))
        blocked = [asyncio.create_task(execute_tool_handler(Blocking("b"), {})) for _ in range(3)]
        try:
            await asyncio.sleep(0)  # they take the workers first
            assert await asyncio.wait_for(execute_tool_handler(Publish("p"), {}), 3.0) == ["stopped"]
            assert not any(task.done() for task in blocked), "a blocking tool held up the event loop"
        finally:
            release.set()
        assert await asyncio.wait_for(asyncio.gather(*blocked), 10.0) == [["done"]] * 3

    asyncio.run(scenario())
