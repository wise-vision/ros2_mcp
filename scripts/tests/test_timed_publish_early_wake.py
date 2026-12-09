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
"""A timed publish must never publish faster than the requested frequency,
even when the event loop's sleep returns early.

uvloop (libuv) timers have millisecond granularity: a delay under 0.5 ms
rounds to "now" and a timer can fire up to about 1 ms early. A loop that
assumes ``sleep(x)`` lasts at least ``x`` then bursts near the deadline
(messages 0.01 ms apart). These tests drive ``run_timed_publish_loop``
through its ``clock=`` / ``sleep=`` injection points with a virtual clock, so
they are deterministic and wait for nothing: models of an early-waking sleep
decide how far the virtual clock moves per ``sleep`` call.

The one real-loop test needs uvloop and is skipped where it is absent; the
virtual-clock tests are the gate.

Pure Python (asyncio only); the module under test has no rclpy import.
"""
import asyncio
import importlib.util
import math
import pathlib
import sys

import pytest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
MODULE = REPO_ROOT / "server" / "timed_publish.py"


def _load():
    spec = importlib.util.spec_from_file_location("timed_publish", MODULE)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["timed_publish"] = mod
    spec.loader.exec_module(mod)
    return mod


tp = _load()

# The timer granularity the tests assume (libuv: one millisecond). Written
# out here on purpose: the tests must not follow a changed constant.
MS = 0.001
# A runaway-loop guard for the fake sleeps: a loop that spins on zero-length
# sleeps would never end on a virtual clock, so the fake raises instead.
SPIN_GUARD = 20_000
# Float noise allowed when comparing virtual times.
EPS = 1e-9


# ------------------------------------------------------------- early-wake models


def exact_model(request):
    """A sleep that lasts exactly as asked (stock asyncio, as far as it matters)."""
    return request


def uvloop_model(request):
    """libuv: under 0.5 ms returns at once; otherwise the request rounded
    DOWN to whole milliseconds (so it can be up to 1 ms early)."""
    if request < 0.0005:
        return 0.0
    return math.floor(request / MS + 1e-9) * MS


def always_0_7ms_early_model(request):
    """Every sleep returns 0.7 ms before it was due (never before now)."""
    return max(0.0, request - 0.0007)


def broken_then_exact_model():
    """A broken timer: the first 50 sleeps return without advancing the clock
    at all, later ones are exact. Returns (model, calls)."""
    calls = {"n": 0}

    def model(request):
        calls["n"] += 1
        return 0.0 if calls["n"] <= 50 else request

    return model, calls


class Run:
    """Everything a virtual-clock run records."""

    def __init__(self):
        self.now = 0.0
        self.publish_times = []
        self.sleep_calls = 0
        self.sleep_requests = []
        self.outcome = None

    @property
    def count(self):
        return len(self.publish_times)

    def min_gap(self):
        times = self.publish_times
        return min((b - a for a, b in zip(times, times[1:])), default=None)


def run_virtual(
    model, frequency, duration, *, on_sleep=None, context_ok=None, stop_signal=None, origin=1000.0
):
    """Run the loop on a virtual clock that starts at ``origin`` (default
    1000.0 s: a non-zero start, like a real monotonic clock).
    ``model(request) -> seconds advanced``."""
    run = Run()
    run.now = origin
    run.elapsed = 0.0

    def clock():
        return run.now

    async def sleep(seconds):
        run.sleep_calls += 1
        run.sleep_requests.append(seconds)
        if run.sleep_calls > SPIN_GUARD:
            raise AssertionError(
                f"spin: {run.sleep_calls} sleep calls, {run.count} publishes, "
                f"last requests {run.sleep_requests[-5:]}"
            )
        if on_sleep is not None:
            on_sleep(run, seconds)
        run.now += model(seconds)

    def publish():
        run.publish_times.append(run.now - origin)

    async def scenario():
        return await tp.run_timed_publish_loop(
            publish,
            frequency=frequency,
            duration=duration,
            clock=clock,
            sleep=sleep,
            context_ok=context_ok,
            stop_signal=stop_signal,
        )

    run.outcome = asyncio.run(scenario())
    run.elapsed = run.now - origin
    return run


CASES = [
    (100.0, 0.3),
    (10.0, 1.0),
    (1000.0, 0.05),
    (3.0, 1.0),
    (30.0, 0.25),
]
CASE_IDS = [f"{f:g}Hz_x_{d:g}s" for f, d in CASES]


def tolerance_for(frequency):
    """The gap tolerance a test accepts: 1 ms of timer granularity, but never
    more than half an interval (at 1000 Hz one interval IS one millisecond)."""
    return min(MS, 0.5 / frequency)


def assert_never_faster_than_asked(run, frequency, duration):
    interval = 1.0 / frequency
    bound = math.floor(duration * frequency) + 1
    assert run.count <= bound, (
        f"{run.count} publishes, at most {bound} allowed; gaps in ms: "
        f"{[round((b - a) * 1000, 3) for a, b in zip(run.publish_times, run.publish_times[1:])][-8:]}"
    )
    gap = run.min_gap()
    if gap is not None:
        assert gap >= interval - tolerance_for(frequency) - EPS, (
            f"two publishes only {gap * 1000:.3f} ms apart, interval is {interval * 1000:.3f} ms"
        )
    assert run.sleep_calls <= 3 * run.count + 3, (
        f"{run.sleep_calls} sleep calls for {run.count} publishes (busy spin)"
    )
    # The loop is alive: it publishes about as often as asked, and never
    # outlives its duration.
    assert run.count >= math.floor(duration * frequency) - 1, run.count
    assert run.elapsed <= duration + EPS, f"loop ran {run.elapsed} s for a {duration} s duration"
    assert run.outcome["published_count"] == run.count
    assert run.outcome["stopped_by"] is None


# ----------------------------------------------------------------- the models


@pytest.mark.parametrize("frequency,duration", CASES, ids=CASE_IDS)
def test_uvloop_sleep_model_never_publishes_faster_than_asked(frequency, duration):
    run = run_virtual(uvloop_model, frequency, duration)
    assert_never_faster_than_asked(run, frequency, duration)


@pytest.mark.parametrize("frequency,duration", CASES, ids=CASE_IDS)
def test_sleep_always_0_7ms_early_never_publishes_faster_than_asked(frequency, duration):
    run = run_virtual(always_0_7ms_early_model, frequency, duration)
    assert_never_faster_than_asked(run, frequency, duration)


@pytest.mark.parametrize("origin", [0.0, 1000.0], ids=["clock_from_0", "clock_from_1000"])
@pytest.mark.parametrize("frequency,duration", CASES, ids=CASE_IDS)
def test_exact_sleep_model_publishes_one_per_interval(frequency, duration, origin):
    """Stock-asyncio-like sleeps: the count is the same as before the fix, one
    publish per interval starting at once (the one at the deadline is not made).
    Both a clock that starts at 0 and one that starts at 1000 s: float rounding
    of ``end - clock()`` must not add a publish at the deadline."""
    run = run_virtual(exact_model, frequency, duration, origin=origin)
    assert run.count == math.ceil(duration * frequency - 1e-9), run.publish_times
    assert_never_faster_than_asked(run, frequency, duration)
    # exact sleeps: every publish is on its interval, not just within tolerance
    for index, at in enumerate(run.publish_times):
        assert at == pytest.approx(index / frequency, abs=1e-6)


def test_exact_sleep_counts_named_in_the_requirements():
    for origin in (0.0, 1000.0):
        assert run_virtual(exact_model, 100.0, 0.3, origin=origin).count == 30
        assert run_virtual(exact_model, 10.0, 1.0, origin=origin).count == 10


def test_broken_timer_does_not_burst_and_the_loop_still_ends():
    """The first 50 sleeps return at once without moving the clock."""
    model, calls = broken_then_exact_model()
    seen_in_phase = []

    def on_sleep(run, _seconds):
        if calls["n"] < 50:  # the 50 broken sleeps are still to come / running
            seen_in_phase.append(run.count)

    run = run_virtual(model, 10.0, 1.0, on_sleep=on_sleep)
    # the broken phase: at most one publish beyond the very first one
    assert max(seen_in_phase) <= 2, seen_in_phase
    # bounded: one sleep per wake, so the broken phase costs exactly its 50 calls
    assert run.sleep_calls <= 50 + 3 * run.count + 3, run.sleep_calls
    assert run.count <= math.floor(1.0 * 10.0) + 1
    gap = run.min_gap()
    assert gap is None or gap >= 0.1 - tolerance_for(10.0) - EPS
    assert run.elapsed <= 1.0 + EPS
    assert run.outcome["stopped_by"] is None


# ------------------------------------------------------------------ late wakes
#
# A late wake must never be "made up for": after a late publish the next one is
# one interval after it, so the rate may fall below the requested one, but two
# publishes are never closer than one interval (and a stall is not followed by
# a catch-up burst).

LATE_CASES = [(100.0, 0.3), (10.0, 1.0), (1000.0, 0.05)]
LATE_CASE_IDS = [f"{f:g}Hz_x_{d:g}s" for f, d in LATE_CASES]
LATE_FACTORS = [0.3, 1.5, 5.0]
LATE_FACTOR_IDS = [f"late_{x:g}_intervals" for x in LATE_FACTORS]


def late_model(frequency, intervals_late):
    """Every sleep takes its request plus ``intervals_late`` intervals."""
    lateness = intervals_late / frequency

    def model(request):
        return request + lateness

    return model


def stall_then_exact_model(frequency, stall_intervals):
    """The first sleep is late by ``stall_intervals`` intervals, the rest exact."""
    calls = {"n": 0}

    def model(request):
        calls["n"] += 1
        return request + (stall_intervals / frequency if calls["n"] == 1 else 0.0)

    return model


def alternating_early_late_model(frequency):
    """Sleeps alternate: 0.7 ms early, then 3 intervals late, and so on."""
    calls = {"n": 0}

    def model(request):
        calls["n"] += 1
        if calls["n"] % 2 == 1:
            return max(0.0, request - 0.0007)
        return request + 3.0 / frequency

    return model


def assert_never_faster_than_asked_when_late(run, frequency, duration, *, tolerance):
    interval = 1.0 / frequency
    bound = math.floor(duration * frequency) + 1
    assert 1 <= run.count <= bound, f"{run.count} publishes, between 1 and {bound} allowed"
    gap = run.min_gap()
    if gap is not None:
        assert gap >= interval - tolerance - EPS, (
            f"two publishes only {gap * 1000:.3f} ms apart, interval is {interval * 1000:.3f} ms"
        )
    assert all(at < duration - EPS for at in run.publish_times), (
        f"published at or after the {duration} s deadline: {run.publish_times[-3:]}"
    )
    assert run.sleep_calls <= 3 * run.count + 3, (
        f"{run.sleep_calls} sleep calls for {run.count} publishes (busy spin)"
    )
    assert run.outcome["published_count"] == run.count
    assert run.outcome["stopped_by"] is None


@pytest.mark.parametrize("intervals_late", LATE_FACTORS, ids=LATE_FACTOR_IDS)
@pytest.mark.parametrize("frequency,duration", LATE_CASES, ids=LATE_CASE_IDS)
def test_every_sleep_late_never_publishes_closer_than_one_interval(
    frequency, duration, intervals_late
):
    run = run_virtual(late_model(frequency, intervals_late), frequency, duration)
    # Late wakes are never early: not one interval minus a tolerance, one interval.
    assert_never_faster_than_asked_when_late(run, frequency, duration, tolerance=0.0)
    # And the rate is lower than asked, never higher: with every wake late by
    # L intervals a publish comes every 1 + L intervals (the first at once).
    if intervals_late >= 1.0:
        assert run.count < math.floor(duration * frequency) + 1 or run.count == 1


STALL_CASES = [(100.0, 0.5), (10.0, 5.0), (1000.0, 0.1)]
STALL_CASE_IDS = [f"{f:g}Hz_x_{d:g}s" for f, d in STALL_CASES]


@pytest.mark.parametrize("frequency,duration", STALL_CASES, ids=STALL_CASE_IDS)
def test_one_long_stall_is_not_followed_by_a_catch_up_burst(frequency, duration):
    run = run_virtual(stall_then_exact_model(frequency, 20.0), frequency, duration)
    interval = 1.0 / frequency
    assert_never_faster_than_asked_when_late(run, frequency, duration, tolerance=0.0)
    gaps = [b - a for a, b in zip(run.publish_times, run.publish_times[1:])]
    # the test is not vacuous: the stall happened and the loop went on publishing after it
    assert max(gaps) >= 20 * interval - EPS, gaps[:4]
    assert run.count >= 4, run.publish_times
    # after the stall: one publish per interval, exactly as before it
    assert gaps[-1] == pytest.approx(interval, abs=1e-6)


@pytest.mark.parametrize("frequency,duration", CASES, ids=CASE_IDS)
def test_alternating_early_and_late_wakes_never_burst(frequency, duration):
    run = run_virtual(alternating_early_late_model(frequency), frequency, duration)
    assert_never_faster_than_asked_when_late(
        run, frequency, duration, tolerance=tolerance_for(frequency)
    )


# --------------------------------------------------------------- stop / cancel


def test_stop_flag_set_during_an_early_wake_publishes_nothing_more():
    """The sleep is woken early *by the stop*: the loop must not publish on
    its re-check, not even when a publish would have been due."""
    signal = tp.StopSignal()
    stopped_at = {}

    def on_sleep(run, _seconds):
        if run.sleep_calls == 4:
            signal.stop("test")
            stopped_at["count"] = run.count

    # a sleep that, once stopped, returns far past the due time: a publish
    # would be due on the re-check if the flag were not looked at first
    run = run_virtual(exact_model, 10.0, 5.0, on_sleep=on_sleep, stop_signal=signal)
    assert run.outcome["stopped_by"] == "test"
    assert run.count == stopped_at["count"], "published after the stop flag was set"


def test_stop_flag_set_during_an_uvloop_early_wake_publishes_nothing_more():
    signal = tp.StopSignal()
    stopped_at = {}

    def on_sleep(run, _seconds):
        if run.sleep_calls == 7:
            signal.stop("test")
            stopped_at["count"] = run.count

    run = run_virtual(uvloop_model, 100.0, 1.0, on_sleep=on_sleep, stop_signal=signal)
    assert run.outcome["stopped_by"] == "test"
    assert run.count == stopped_at["count"]
    assert run.sleep_calls == 7  # no further wait once stopped


def test_nothing_can_run_between_the_stop_check_and_the_publish():
    """Ordering guarantee under early wakes. ``context_ok`` runs after the stop
    check and right before ``publish()``; from there a stopper is scheduled
    with ``call_soon``. It can only run if the loop task yields before it
    publishes, so a stop message must still be the last message: an ``await``
    inserted between the stop check and the publish would let the stopper
    set the flag and publish its message first, and the loop would then
    publish again after it."""

    async def scenario():
        registry = tp.TimedPublishRegistry()
        loop = asyncio.get_running_loop()
        records = []
        context_calls = [0]

        async def early_sleep(_seconds):
            # Returns early, always: yields once, like a real timer wait, and
            # comes back at once. The loop keeps waiting until it is due.
            await asyncio.sleep(0)

        def stopper():
            assert registry.cancel("/cmd_vel") is True
            records.append("STOP")  # no await between the stop and this publish

        def context_ok():
            context_calls[0] += 1
            if context_calls[0] == 3:
                loop.call_soon(stopper)
            return True

        outcome = await tp.run_registered_timed_publish(
            registry,
            "/cmd_vel",
            lambda: records.append("move"),
            frequency=100.0,
            duration=30.0,
            context_ok=context_ok,
            sleep=early_sleep,
        )
        assert outcome["stopped_by"] == "cancel_active_publish"
        assert records[-1] == "STOP", records
        assert records.count("STOP") == 1 and records.count("move") == 3, records

    asyncio.run(scenario())


def test_nothing_can_run_between_a_wake_and_the_publish_it_leads_to():
    """The same guarantee from the other side: a stopper is scheduled with
    ``call_soon`` from inside the sleep, just before the wake that makes the
    next publish due. The loop task runs on from the wake to the publish
    without yielding, so the stopper only gets to run after that publish; an
    ``await`` anywhere between the stop-flag check and ``publish()`` would let
    it run first and the loop would publish after the stop message."""

    async def scenario():
        loop = asyncio.get_running_loop()
        signal = tp.StopSignal()
        records = []
        now = [0.0]
        sleeps = [0]

        def stopper():
            signal.stop("test")
            records.append("STOP")  # no await between the stop and this publish

        async def sleep(seconds):
            await asyncio.sleep(0)  # a real wait yields to the loop
            now[0] += seconds
            sleeps[0] += 1
            if sleeps[0] == 3:
                loop.call_soon(stopper)

        outcome = await tp.run_timed_publish_loop(
            lambda: records.append("move"),
            frequency=10.0,
            duration=60.0,
            clock=lambda: now[0],
            sleep=sleep,
            stop_signal=signal,
        )
        assert outcome["stopped_by"] == "test"
        assert records[-1] == "STOP", records
        assert records.count("STOP") == 1, records

    asyncio.run(scenario())


def test_cancelled_error_still_propagates_from_an_early_sleep():
    async def sleep(_seconds):
        raise asyncio.CancelledError

    async def scenario():
        await tp.run_timed_publish_loop(
            lambda: None, frequency=10.0, duration=1.0, clock=lambda: 0.0, sleep=sleep
        )

    with pytest.raises(asyncio.CancelledError):
        asyncio.run(scenario())


def test_loop_never_outlives_its_duration_when_every_sleep_is_early():
    """Whatever the early-wake model, the wait is bounded by the deadline."""
    for model in (uvloop_model, always_0_7ms_early_model, exact_model):
        run = run_virtual(model, 0.5, 1.2)  # 2 s interval, 1.2 s duration
        assert run.count == 1
        assert run.elapsed <= 1.2 + EPS
        assert run.elapsed >= 1.2 - 2 * MS
        assert max(run.sleep_requests) <= 1.2 + EPS


# ------------------------------------------------------------------ real uvloop


def test_real_uvloop_never_bursts_at_100hz():
    """The measured defect: on a uvloop loop, 100 Hz x 0.3 s published up to 80
    times. The loop is created explicitly; the uvloop policy is NOT installed,
    so nothing leaks into other tests. Skipped where uvloop is absent."""
    uvloop = pytest.importorskip("uvloop")
    counts = []
    for _ in range(20):
        calls = []
        loop = uvloop.new_event_loop()
        try:
            loop.run_until_complete(
                tp.run_timed_publish_loop(
                    lambda: calls.append(1), frequency=100.0, duration=0.3
                )
            )
        finally:
            loop.close()
        counts.append(len(calls))
    assert max(counts) <= 31, counts
