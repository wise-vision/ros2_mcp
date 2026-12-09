#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""Asyncio machinery for the timed (frequency x duration) publishing tools.

Design (documented on the ``ros2_topic_publish`` tool description):

- A timed publish runs as a coroutine on the server's event loop, inside the
  MCP request's own task. It never occupies an ``asyncio.to_thread`` worker,
  so timed publishes cannot fill the bounded worker pool and delay a stop
  call, and cancelling the request (an MCP ``notifications/cancelled``)
  cancels the publish loop itself and ends the request as ``CancelledError``.
- Only one timed publish runs per topic at a time, tracked by
  :class:`TimedPublishRegistry`; the key is the topic name as ROS resolved it
  (namespace and remaps applied), so every spelling of one topic is one key.
- A new publish to the topic (timed or single) or ``cancel_active_publish``
  stops the old loop through its :class:`StopSignal`, not by cancelling its
  task: a cancelled request gets no reply from the MCP SDK, so the stopped
  call would never answer. The stopped loop returns normally and its tool
  reports ``status: "stopped"``. The ordering guarantee: the stopper sets the
  flag and then publishes with no ``await`` in between, and the old loop
  checks the flag immediately before every publish with no ``await`` between
  the check and the publish. The event loop is single-threaded, so the old
  loop can never publish again after the flag is set — the stop message is
  always the last message on the topic. This needs no ``Task.uncancel``, so
  it works on Python 3.10 as well as 3.12+.
- Every inter-publish wait is bounded by the remaining time to the deadline,
  so a publish interval longer than the remaining duration cannot outlive
  the request (``frequency=0.001, duration=300`` ends after 300 s, not after
  the 1000 s interval).
- ``duration`` is bounded by ``MAX_PUBLISH_DURATION_SEC`` and ``frequency`` by
  ``MAX_PUBLISH_FREQUENCY_HZ``.

This module is deliberately free of rclpy imports: the timing/cancel logic
is pure ``asyncio`` and is exercised on the host without ROS 2 by
``scripts/tests/test_timed_publish.py``. The rclpy-side behaviour (real
publishers, real dispatch) is covered by ``tests/timed_publish_test.py`` in
the ROS 2 CI containers.
"""

import asyncio
import math
from collections.abc import Awaitable, Callable

# Longest continuous publish a single tool call may run. A robot safety bound:
# a caller that needs longer re-issues the call (or streams separate publishes).
MAX_PUBLISH_DURATION_SEC = 300.0
# Fastest publish rate a single timed call may request. A robot safety bound:
# a rate far above anything a controller needs only floods the topic.
MAX_PUBLISH_FREQUENCY_HZ = 1000.0

# How long a single publish keeps its publisher alive for the acknowledgment of
# reliable subscribers. 5 s is the value that was measured: with it a "stop"
# sent as the first publish after a fresh server start arrived 56 of 56 times
# (without the wait it was lost in 2 of 40 starts).
PUBLISH_ACK_TIMEOUT_SEC = 5.0
# Pause between two acknowledgment checks. A check costs about 0.1 ms.
PUBLISH_ACK_POLL_INTERVAL_SEC = 0.005

# Why a timed loop was stopped (the ``stopped_by`` field of the tool result).
STOPPED_BY_NEWER_PUBLISH = "newer_publish"
STOPPED_BY_CANCEL_ACTIVE_PUBLISH = "cancel_active_publish"


def _wake(waker: "asyncio.Future") -> None:
    if not waker.done():
        waker.set_result(None)


class StopSignal:
    """Stop flag of one timed-publish loop, plus a sleep that wakes when it is set.

    Event-loop only. Setting the flag is synchronous, so a caller can set it
    and publish with no ``await`` in between (see the module docstring).
    """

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


class TimedPublishRegistry:
    """The running timed-publish loop per topic (key = topic name as ROS resolved it).

    Event-loop only: every method must be called from the server's event loop
    thread (the tool dispatch already guarantees this), so a plain dict needs
    no lock. Loops are stopped by setting their :class:`StopSignal`; a stopped
    loop never publishes again (see the module docstring).
    """

    def __init__(self) -> None:
        self._signals: dict[str, StopSignal] = {}

    @staticmethod
    def key_for(node, topic_name: str) -> str:
        """The registry key of ``topic_name``: the name ROS itself resolves
        for ``node`` (namespace and remap rules applied), so a relative and an
        absolute spelling of one topic share a key. Raises ``ValueError`` for
        a name ROS rejects."""
        return node.resolve_topic_name((topic_name or "").strip())

    def begin(self, topic_key: str) -> StopSignal:
        """Become the timed publish on ``topic_key``: stop the loop already
        registered there (if any) and register a new signal for the caller."""
        self.cancel(topic_key, STOPPED_BY_NEWER_PUBLISH)
        signal = StopSignal()
        self._signals[topic_key] = signal
        return signal

    def end(self, topic_key: str, signal: StopSignal) -> None:
        """Drop ``topic_key``, but only while it still maps to ``signal``:
        a loop that was replaced must not unregister its successor."""
        if self._signals.get(topic_key) is signal:
            del self._signals[topic_key]

    def cancel(self, topic_key: str, reason: str = STOPPED_BY_CANCEL_ACTIVE_PUBLISH) -> bool:
        """Stop the loop registered for ``topic_key`` and unregister it.
        Returns True when a loop was registered, False when no timed publish
        runs on the topic. Synchronous: the caller may publish right after."""
        signal = self._signals.pop(topic_key, None)
        if signal is None:
            return False
        signal.stop(reason)
        return True

    def active_topics(self) -> list[str]:
        return sorted(self._signals)


def validate_timed_publish_args(frequency: float | None, duration: float | None) -> str | None:
    """Return an error message when a timed publish request is invalid, else None.

    ``frequency``/``duration`` must be provided together for a timed publish;
    when either is None this is a single publish and there is nothing to
    validate. Error strings keep the long-standing wording of
    ``ros2_topic_publish`` where it existed.
    """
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
    """Publish ``publish()`` every ``1/frequency`` seconds until one of:

    - ``duration`` elapsed (checked against the deadline before every publish
      and every wait, so the loop cannot outlive its duration),
    - ``context_ok()`` returns False (ROS 2 context shut down),
    - ``stop_signal`` is stopped (the loop returns normally),
    - the surrounding task is cancelled (``CancelledError`` propagates).

    Returns ``{"published_count", "elapsed_sec", "stopped_by"}``
    (``stopped_by`` is None unless the signal stopped the loop). The first
    publish is immediate; each wait is ``min(interval, remaining-to-deadline)``
    and wakes early when the signal is stopped.

    ``clock``/``sleep`` are injection points for the tests (virtual time);
    they default to the running event loop's clock and the signal's sleep.
    """
    if stop_signal is None:
        stop_signal = StopSignal()
    if clock is None:
        clock = asyncio.get_running_loop().time
    if sleep is None:
        sleep = stop_signal.sleep
    interval = 1.0 / frequency
    start = clock()
    end = start + duration
    published_count = 0
    while True:
        # ORDERING GUARANTEE: this check and the publish() below have no
        # ``await`` between them. A caller that stops this loop sets the flag
        # and publishes its own message synchronously, so once the flag is
        # set this loop can never publish again: the stop message is last.
        if stop_signal.stopped_by is not None:
            break
        remaining = end - clock()
        if remaining <= 0:
            break
        if context_ok is not None and not context_ok():
            break
        publish()
        published_count += 1
        await sleep(min(interval, remaining))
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
) -> dict:
    """Run one timed-publish loop as the current task, registered for
    ``topic_key``: starting it stops any loop already registered on that
    topic, and the teardown is identity-guarded so a replaced loop cannot
    unregister its successor. Used by both publishing tools; see the module
    docstring for the ordering guarantees this provides. ``sleep`` is a test
    injection point."""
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
    """Wait until ``is_acknowledged()`` is true or ``timeout_sec`` has passed.

    ``is_acknowledged`` must answer at once (it is called on the event loop);
    between two calls the loop is free for other requests. Returns whether the
    acknowledgment arrived in time; a check that is already true costs no
    pause. Cancelling the awaiting task ends the wait with ``CancelledError``.
    """
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout_sec
    while True:
        if is_acknowledged():
            return True
        remaining = deadline - loop.time()
        if remaining <= 0:
            return False
        await asyncio.sleep(min(poll_interval_sec, remaining))
