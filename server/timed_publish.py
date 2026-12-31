#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""Timed (frequency x duration) publishing on the server's event loop, and the rules for who may publish next.

- A timed publish runs in its request's own task, not in a worker thread: it cannot fill the worker pool, and
  cancelling the request ends it.
- One loop per topic. The key is the name ROS resolved, so every spelling of a topic is the same key.
- A newer publish or ``cancel_active_publish`` stops the loop through its :class:`StopSignal`, not by cancelling its
  task: a cancelled request gets no reply from the MCP SDK. Whoever stops a loop sets the flag and publishes with no
  ``await`` in between, and the loop checks the flag right before each publish, also without an ``await``. So nothing
  of the old loop can follow the stop message.
- The rate can be lower than asked, never higher: a late publish moves all later ones, there is no catch-up burst.

No rclpy here: this is plain asyncio.
"""

import asyncio
import math
import time
from collections.abc import Awaitable, Callable

# Longest continuous publish a single tool call may run. A robot safety bound:
# a caller that needs longer re-issues the call (or streams separate publishes).
MAX_PUBLISH_DURATION_SEC = 300.0
# Fastest publish rate a single timed call may request. A robot safety bound:
# a rate far above anything a controller needs only floods the topic.
MAX_PUBLISH_FREQUENCY_HZ = 1000.0

# uvloop timers tick in whole milliseconds and can fire up to 1 ms early.
TIMER_GRANULARITY_SEC = 0.001
# Float noise allowed when comparing times on the loop clock (a nanosecond).
_CLOCK_EPSILON_SEC = 1e-9

# How long a single publish waits for reliable subscribers to acknowledge the message.
PUBLISH_ACK_TIMEOUT_SEC = 5.0
PUBLISH_ACK_POLL_INTERVAL_SEC = 0.005

# Why a timed loop was stopped (the ``stopped_by`` field of the tool result).
STOPPED_BY_NEWER_PUBLISH = "newer_publish"
STOPPED_BY_CANCEL_ACTIVE_PUBLISH = "cancel_active_publish"


def _wake(waker: "asyncio.Future") -> None:
    if not waker.done():
        waker.set_result(None)


class StopSignal:
    """Stop flag of one timed-publish loop, plus a sleep that wakes when it is set."""

    def __init__(self) -> None:
        self.stopped_by: str | None = None
        self._waker: asyncio.Future | None = None

    def stop(self, reason: str) -> None:
        if self.stopped_by is None:  # the first reason stays
            self.stopped_by = reason
        if self._waker is not None:
            _wake(self._waker)

    async def sleep(self, seconds: float) -> None:
        """Sleep ``seconds``, or less when :meth:`stop` is called meanwhile.
        A cancellation of the awaiting task is not swallowed here."""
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
    """A single message that waits for its publisher to connect. Sent once, when the pause is over or when a newer
    call hurries it; never once its request has been cancelled. ``sent`` is what the request waits for:
    cancelling the request cancels it at that moment, before the request itself gets to run again."""

    def __init__(self, publish: Callable[[], None]) -> None:
        self._publish = publish
        self.sent = asyncio.get_running_loop().create_future()

    def send(self) -> None:
        if self.sent.done():
            return
        try:
            self._publish()
        except Exception as e:
            self.sent.set_exception(e)  # for its own request, not for the one that hurried it
        else:
            self.sent.set_result(None)


class TimedPublishRegistry:
    """The running loop and the pausing message of each topic. Use it from the event loop thread only."""

    def __init__(self) -> None:
        self._signals: dict[str, StopSignal] = {}
        self._pausing: dict[str, _PausingMessage] = {}

    @staticmethod
    def key_for(node, topic_name: str) -> str:
        """The name ROS resolves for ``node``. Raises ``ValueError`` for a name ROS rejects."""
        return node.resolve_topic_name((topic_name or "").strip())

    async def send_after(self, topic_key: str, pause_sec: float, publish: Callable[[], None]) -> None:
        """Stop the loop on ``topic_key``, then ``publish()`` after a pause, or at once when anything newer
        arrives on the topic (a message, a timed publish, a cancel). So messages go out in the order they were
        asked for, nothing follows a newer stop, and nobody ever waits for somebody else's pause. A request that
        is cancelled during the pause publishes nothing."""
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
        """Register a new loop for ``topic_key`` and stop the one that ran there."""
        self.cancel(topic_key, STOPPED_BY_NEWER_PUBLISH)
        signal = StopSignal()
        self._signals[topic_key] = signal
        return signal

    def end(self, topic_key: str, signal: StopSignal) -> None:
        """Unregister ``signal``; a loop that was replaced must not unregister its successor."""
        if self._signals.get(topic_key) is signal:
            del self._signals[topic_key]

    def cancel(self, topic_key: str, reason: str = STOPPED_BY_CANCEL_ACTIVE_PUBLISH) -> bool:
        """Stop the loop on ``topic_key``. Returns whether there was one."""
        message = self._pausing.pop(topic_key, None)
        if message is not None:
            message.send()  # it was asked for first, so it goes first
        signal = self._signals.pop(topic_key, None)
        if signal is None:
            return False
        signal.stop(reason)
        return True


def validate_timed_publish_args(frequency: float | None, duration: float | None) -> str | None:
    """Why a timed publish cannot run, or None. Without both numbers it is a single publish: nothing to check."""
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
    """Call ``publish()`` every ``1/frequency`` seconds, the first time at once, until ``duration`` is over,
    ``context_ok()`` is false or ``stop_signal`` is set. A cancelled task ends with ``CancelledError``.

    After a publish at ``t``, the n-th, the next is due at ``max(start + n * interval, t + interval)``. The second term
    prevents a burst after a late one; the first keeps the schedule from creeping forward after one that was accepted
    slightly early. A wait can end early; that wake counts as due only within ``slack`` of the due time, otherwise the
    loop waits again. So two publishes are never closer than one interval minus ``slack``.

    ``context_ok`` must not touch the stop signal: it runs between the flag check and ``publish()``.
    ``clock`` and ``sleep`` exist for tests with virtual time.
    """
    if stop_signal is None:
        stop_signal = StopSignal()
    if clock is None:
        # Not loop.time: uvloop's only ticks in whole milliseconds.
        clock = time.monotonic
    if sleep is None:
        sleep = stop_signal.sleep
    interval = 1.0 / frequency
    # At most half an interval, so that two publishes at 1000 Hz are still 0.5 ms apart.
    slack = min(TIMER_GRANULARITY_SEC, interval / 2)
    start = clock()
    end = start + duration
    published_count = 0
    due = start  # when the next publish is due; the first is immediate
    expected_wake: float | None = None  # when the last sleep was meant to return
    while True:
        # No await between this check and publish(): see the module docstring.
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
            wait = remaining  # the last publish is done: wait out the duration
        else:
            wait = due - now
        if woke_early:
            if remaining <= TIMER_GRANULARITY_SEC:
                break  # woken early within one timer tick of the deadline: that is the deadline
            wait = max(wait, TIMER_GRANULARITY_SEC)  # a shorter wait may not move the clock
        wait = min(wait, remaining)  # never wait past the deadline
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
    """Run one loop as the current task, registered for ``topic_key``. A caller that starts this in a new task passes the
    ``signal`` from ``registry.begin``, because a stop may arrive before that task runs."""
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
    """Whether ``is_acknowledged()``, which must not block, becomes true within ``timeout_sec``."""
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout_sec
    while True:
        if is_acknowledged():
            return True
        remaining = deadline - loop.time()
        if remaining <= 0:
            return False
        await asyncio.sleep(min(poll_interval_sec, remaining))
