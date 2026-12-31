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
"""The newest call on a topic wins, whatever the order and timing of publishes, cancels and withdrawn requests."""

import asyncio
import json
import random
import time
from types import SimpleNamespace

import pytest

from server import ros2_manager as rm
from server import server as srv
from server import timed_publish, tools_ros2, tools_ros2_extended

FLOAT = "std_msgs/msg/Float64"
SEQUENCES = 400


class FakePublisher:
    """Publishes into the log of its topic. The value of a message is the number of the call it belongs to."""

    def __init__(self, log):
        self._log, self.alive = log, True

    def publish(self, message):
        assert self.alive, "published after its publisher was destroyed"
        self._log.append(("publish", int(message.data)))

    def get_subscription_count(self):
        return 1

    def wait_for_all_acked(self, _timeout):
        return True


@pytest.fixture
def world(start_ros, monkeypatch):
    # monkeypatch is undone before the shutdown of start_ros: from Lyrical on, that destroys publishers until none is
    # left, which a fake never achieves.
    start_ros()
    # Without time.sleep: a loop that blocked the server would otherwise take hours to fail here.
    monkeypatch.setattr(timed_publish, "time", SimpleNamespace(monotonic=time.monotonic))
    monkeypatch.setenv("MCP_ROS_DISCOVERY_WARMUP", "false")
    monkeypatch.setattr(tools_ros2, "_ros_instance", None)
    monkeypatch.setattr(tools_ros2_extended, "_ros_extended", None)
    monkeypatch.setattr(rm, "BEST_EFFORT_PAUSE_SEC", 0.02)
    srv.configure_tools(read_only=False)
    manager = tools_ros2.get_ros()
    logs, publishers = {}, []

    def create(_type, topic, _qos):
        publishers.append(FakePublisher(logs[topic]))
        return publishers[-1]

    def destroy(publisher):
        publisher.alive = False

    monkeypatch.setattr(manager.node, "create_publisher", create)
    monkeypatch.setattr(manager.node, "destroy_publisher", destroy)
    monkeypatch.setattr(manager, "_best_effort_subscribers", lambda topic: int("best_effort" in topic))
    return manager, logs, publishers


async def _call(name, args):
    return (await srv.call_tool(name, args))[0].text


def _request(kind, topic, number):
    message = {"topic_name": topic, "message_type": FLOAT, "data": {"data": float(number)}}
    drive = {**message, "frequency": 200, "duration": 5}
    return {
        "single": ("ros2_topic_publish", message),
        "drive": ("ros2_topic_publish", drive),
        "several": ("ros2_publish_multiple_topics", {"topics": [drive]}),
        "cancel": ("ros2_topic_publish", {**message, "cancel_active_publish": True}),
    }[kind]


async def _run(seed, topic, log):
    """One sequence. Returns ``(kinds, answers)``; an answer is None for a withdrawn request."""
    rng = random.Random(seed)
    loop = asyncio.get_running_loop()
    kinds, tasks = [], []

    async def client(number, kind):
        log.append(("start", number))
        loop.call_soon(log.append, ("started", number))  # after this call has done all it does at once
        return await _call(*_request(kind, topic, number))

    for number in range(rng.randint(3, 9)):
        kinds.append(rng.choice(["single", "single", "drive", "several", "cancel"]))
        tasks.append(asyncio.ensure_future(client(number, kinds[-1])))
        if rng.random() < 0.25:
            victim = rng.randrange(len(tasks))
            if rng.random() < 0.7:
                await asyncio.sleep(rng.choice([0, 0.003, 0.015]))
            if not tasks[victim].done():
                log.append(("withdraw", victim))
                tasks[victim].cancel()
        pause = rng.choice([None, 0, 0, 0.002, 0.01, 0.019, 0.02, 0.021, 0.05])
        if pause is not None:
            await asyncio.sleep(pause)
    kinds.append("cancel")
    tasks.append(asyncio.ensure_future(client(len(tasks), "cancel")))
    answers = await asyncio.gather(*tasks, return_exceptions=True)
    return kinds, [None if isinstance(a, asyncio.CancelledError) else a for a in answers]


def _violations(kinds, answers, log):
    """The rules, for calls on one topic:

    1. once a call has started or published, nothing of an older call is published any more (an older single message
       that was still pausing goes out first);
    2. a withdrawn request publishes nothing from that moment on;
    3. a single message that was not withdrawn is published exactly once;
    4. a cancel says ``was_active`` when the call before it was a drive, and nobody is left registered at the end.
    """
    newest, withdrawn, published = -1, set(), []
    for event, number in log:
        if event == "started":
            newest = max(newest, number)
        elif event == "withdraw":
            withdrawn.add(number)
        elif event == "publish":
            if published and number < max(published):
                yield f"call {number} published after call {max(published)} had published"
            published.append(number)
            if number < newest:
                yield f"call {number} published after call {newest} had started"
            if number in withdrawn:
                yield f"call {number} published after it was withdrawn"
    for number, (kind, answer) in enumerate(zip(kinds, answers)):
        if isinstance(answer, Exception):
            yield f"call {number} failed: {answer!r}"
        elif kind == "single" and answer is not None:
            if published.count(number) != 1 or json.loads(answer)["status"] != "published":
                yield f"single {number} was published {published.count(number)} times: {answer}"
        elif kind == "drive" and answer is not None:
            if json.loads(answer).get("status") not in ("published", "stopped"):
                yield f"drive {number} answered {answer}"
        elif kind == "several" and answer is not None:
            if "Publishing started" not in answer:
                yield f"several {number} answered {answer}"
        elif kind == "cancel" and answer is not None:
            if published.count(number):
                yield f"cancel {number} published something"
            before = number - 1
            if before >= 0 and kinds[before] in ("drive", "several") and before not in withdrawn:
                if json.loads(answer)["was_active"] is not True:
                    yield f"cancel {number} missed the drive {before}"


@pytest.mark.parametrize("reliability", ["reliable", "best_effort"])
def test_the_newest_call_wins_in_any_order(world, reliability):
    manager, logs, publishers = world
    topics = {seed: f"/{reliability}_{seed}" for seed in range(SEQUENCES)}
    logs.update({topic: [] for topic in topics.values()})

    async def scenario():
        results = []
        start = time.monotonic()
        for first in range(0, SEQUENCES, 20):  # some at a time: the timing should stay roughly as asked for
            assert time.monotonic() - start < 60, f"only {first} sequences in 60 s: publishing is far too slow"
            batch = [_run(seed, topics[seed], logs[topics[seed]]) for seed in range(first, min(first + 20, SEQUENCES))]
            results += await asyncio.gather(*batch)
            if any(any(_violations(*result, logs[topics[seed]])) for seed, result in enumerate(results[first:], first)):
                break  # broken code can take seconds per sequence: one failing batch is enough
        return results

    results = asyncio.run(scenario())
    broken = {}
    for seed, (kinds, answers) in enumerate(results):
        found = list(_violations(kinds, answers, logs[topics[seed]]))
        if found:
            broken[seed] = (found, kinds, logs[topics[seed]][:40])
    seed = next(iter(broken), None)
    assert not broken, f"{len(broken)} of {SEQUENCES} sequences, first seed {seed}: {broken[seed]}"
    registry = manager._timed_publish_registry
    assert registry._signals == {} and registry._pausing == {}
    assert not [p for p in publishers if p.alive], "a publisher was never destroyed"
    # The sequences must really contain what the rules are about.
    events = [event for topic in topics.values() for event, _ in logs[topic]]
    assert events.count("withdraw") > 100 and events.count("publish") > 1000
