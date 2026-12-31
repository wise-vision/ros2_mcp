#
#  Copyright (C) 2026 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""Event-loop timed publishing: one loop per resolved topic, stopped via StopSignal (never task cancel)."""

import asyncio
import math
import time
from collections.abc import Awaitable, Callable

MAX_PUBLISH_DURATION_SEC = 300.0
MAX_PUBLISH_FREQUENCY_HZ = 1000.0

# uvloop timers tick in whole milliseconds and can fire up to 1 ms early.
TIMER_GRANULARITY_SEC = 0.001
_CLOCK_EPSILON_SEC = 1e-9

PUBLISH_ACK_TIMEOUT_SEC = 5.0
PUBLISH_ACK_POLL_INTERVAL_SEC = 0.005

STOPPED_BY_NEWER_PUBLISH = "newer_publish"
STOPPED_BY_CANCEL_ACTIVE_PUBLISH = "cancel_active_publish"


def _wake(waker: "asyncio.Future") -> None:
    if not waker.done():
        waker.set_result(None)


class StopSignal:
    def __init__(self) -> None:
        self.stopped_by: str | None = None
        self._waker: asyncio.Future | None = None

    def stop(self, reason: str) -> None:
        if self.stopped_by is None:  # the first reason stays
            self.stopped_by = reason
        if self._waker is not None:
            _wake(self._waker)

    async def sleep(self, seconds: float) -> None:
        loop = asyncio.get_running_loop()
        waker = loop.create_future()
        self._waker = waker
        timer = loop.call_later(seconds, _wake, waker)
        try:
            await waker
        finally:
            timer.cancel()
            self._waker = None


class _PausingMessage:
    def __init__(self, publish: Callable[[], None]) -> None:
        self._publish = publish
        self.sent = asyncio.get_running_loop().create_future()

    def send(self) -> None:
        if self.sent.done():
            return
        try:
            self._publish()
        except Exception as e:
            self.sent.set_exception(e)  # route failure to its own request, not the one hurrying it
        else:
            self.sent.set_result(None)


class TimedPublishRegistry:
    """Per-topic active loop and pausing message; event-loop thread only."""

    def __init__(self) -> None:
        self._signals: dict[str, StopSignal] = {}
        self._pausing: dict[str, _PausingMessage] = {}

    @staticmethod
    def key_for(node, topic_name: str) -> str:
        return node.resolve_topic_name((topic_name or "").strip())

    async def send_after(self, topic_key: str, pause_sec: float, publish: Callable[[], None]) -> None:
        """Stop active loop, then publish after pause_sec (or immediately if a newer call arrives)."""
        self.cancel(topic_key, STOPPED_BY_NEWER_PUBLISH)
        message = _PausingMessage(publish)
        self._pausing[topic_key] = message
        timer = asyncio.get_running_loop().call_later(pause_sec, message.send)
        try:
            await message.sent
        finally:
            timer.cancel()
            if self._pausing.get(topic_key) is message:
                del self._pausing[topic_key]

    def begin(self, topic_key: str) -> StopSignal:
        self.cancel(topic_key, STOPPED_BY_NEWER_PUBLISH)
        signal = StopSignal()
        self._signals[topic_key] = signal
        return signal

    def end(self, topic_key: str, signal: StopSignal) -> None:
        if self._signals.get(topic_key) is signal:
            del self._signals[topic_key]

    def cancel(self, topic_key: str, reason: str = STOPPED_BY_CANCEL_ACTIVE_PUBLISH) -> bool:
        message = self._pausing.pop(topic_key, None)
        if message is not None:
            message.send()  # flush pausing message first so calls stay in arrival order
        signal = self._signals.pop(topic_key, None)
        if signal is None:
            return False
        signal.stop(reason)
        return True


def validate_timed_publish_args(frequency: float | None, duration: float | None) -> str | None:
    if frequency is None or duration is None:
        return None
    for name, value in (("Frequency", frequency), ("Duration", duration)):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return f"{name} must be a number."
        if not math.isfinite(value):
            return f"{name} must be a finite number."
    if frequency <= 0:
        return "Frequency must be greater than 0."
    if frequency > MAX_PUBLISH_FREQUENCY_HZ:
        return (
            f"Frequency must be at most {MAX_PUBLISH_FREQUENCY_HZ:g} Hz, got {frequency}. "
            "A higher rate only floods the topic."
        )
    if duration <= 0:
        return "Duration must be greater than 0."
    if duration > MAX_PUBLISH_DURATION_SEC:
        return (
            f"Duration must be at most {MAX_PUBLISH_DURATION_SEC:g} seconds, got {duration}. "
            "For longer streams, publish in repeated chunks or stream single publishes."
        )
    return None


async def run_timed_publish_loop(
    publish: Callable[[], None],
    *,
    frequency: float,
    duration: float,
    context_ok: Callable[[], bool] | None = None,
    clock: Callable[[], float] | None = None,
    sleep: Callable[[float], Awaitable[None]] | None = None,
    stop_signal: StopSignal | None = None,
) -> dict:
    """Publish at most at frequency for duration (no catch-up bursts); context_ok must not touch stop_signal."""
    if stop_signal is None:
        stop_signal = StopSignal()
    if clock is None:
        # Not loop.time: uvloop's only ticks in whole milliseconds.
        clock = time.monotonic
    if sleep is None:
        sleep = stop_signal.sleep
    interval = 1.0 / frequency
    # Cap at half an interval so 1000 Hz publishes stay >= 0.5 ms apart.
    slack = min(TIMER_GRANULARITY_SEC, interval / 2)
    start = clock()
    end = start + duration
    published_count = 0
    due = start
    expected_wake: float | None = None
    while True:
        # No await between this check and publish() so no old message follows a stop.
        if stop_signal.stopped_by is not None:
            break
        now = clock()
        woke_early = expected_wake is not None and now < expected_wake - _CLOCK_EPSILON_SEC
        remaining = end - now
        if remaining <= _CLOCK_EPSILON_SEC:
            break
        if now >= due - slack and due < end - _CLOCK_EPSILON_SEC:
            if context_ok is not None and not context_ok():
                break
            publish()
            published_count += 1
            due = max(start + published_count * interval, now + interval)
            expected_wake = None
            continue
        if due >= end - _CLOCK_EPSILON_SEC:
            wait = remaining
        else:
            wait = due - now
        if woke_early:
            if remaining <= TIMER_GRANULARITY_SEC:
                break
            wait = max(wait, TIMER_GRANULARITY_SEC)  # a shorter wait may not advance uvloop's clock
        wait = min(wait, remaining)
        expected_wake = now + wait
        await sleep(wait)
    return {
        "published_count": published_count,
        "elapsed_sec": round(clock() - start, 3),
        "stopped_by": stop_signal.stopped_by,
    }


async def run_registered_timed_publish(
    registry: TimedPublishRegistry,
    topic_key: str,
    publish: Callable[[], None],
    *,
    frequency: float,
    duration: float,
    context_ok: Callable[[], bool] | None = None,
    sleep: Callable[[float], Awaitable[None]] | None = None,
    signal: StopSignal | None = None,
) -> dict:
    """Pass signal from registry.begin when starting in a new task so stops arriving first are not missed."""
    if signal is None:
        signal = registry.begin(topic_key)
    try:
        return await run_timed_publish_loop(
            publish,
            frequency=frequency,
            duration=duration,
            context_ok=context_ok,
            sleep=sleep,
            stop_signal=signal,
        )
    finally:
        registry.end(topic_key, signal)


async def wait_until_acknowledged(
    is_acknowledged: Callable[[], bool],
    timeout_sec: float,
    poll_interval_sec: float = PUBLISH_ACK_POLL_INTERVAL_SEC,
) -> bool:
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout_sec
    while True:
        if is_acknowledged():
            return True
        remaining = deadline - loop.time()
        if remaining <= 0:
            return False
        await asyncio.sleep(min(poll_interval_sec, remaining))
