/*
 * Copyright (C) 2025 wisevision
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

// The life of a stream session: what is started, what is stopped, and what the poll loop does with the data.

import assert from "node:assert/strict";
import { test } from "node:test";
import { openViewer, settle, sleep, waitFor } from "./harness.mjs";

const NUMBERS = [
  { topic_name: "/a", topic_type: "std_msgs/msg/Float64" },
  { topic_name: "/b", topic_type: "std_msgs/msg/Float64" },
];

/** A host whose sessions each deliver messages with a field named after the session's topic. */
function plotViewer(t) {
  let seq = 0;
  return openViewer(t, {
    topics: NUMBERS,
    config: { preferredKind: "plot" },
    tools: {
      ros2_stream_next: (args, sessions) => {
        const { topic } = sessions.find((s) => s.id === args.session_id);
        return { available: true, seq: ++seq, message: { [`${topic.slice(1)}_value`]: seq } };
      },
    },
  });
}

async function startedViewer(t, options) {
  const viewer = await openViewer(t, options);
  await viewer.ready();
  viewer.click("Start");
  await waitFor(() => viewer.callsTo("ros2_stream_next").length > 0, "the first poll");
  return viewer;
}

async function assertNoMorePolls(viewer) {
  await settle();
  const polls = viewer.callsTo("ros2_stream_next").length;
  await settle();
  assert.equal(viewer.callsTo("ros2_stream_next").length, polls, "the poll loop is still running");
}

test("plot fields are collected from the streamed messages", async (t) => {
  const viewer = await plotViewer(t);
  await viewer.ready();
  viewer.click("Start");
  await waitFor(() => viewer.selectedFields().includes("a_value"), "the field of /a");
  assert.match(viewer.fieldMeta(), /Fields: 1 \| Selected: 1/);
});

test("after a topic switch the loop collects the new topic's fields, not the old session's", async (t) => {
  const viewer = await plotViewer(t);
  await viewer.ready();
  viewer.click("Start");
  await waitFor(() => viewer.selectedFields().includes("a_value"), "the field of /a");

  viewer.hold.push("ros2_stream_stop"); // the old session keeps delivering while /b is selected
  viewer.selectTopic("/b");
  await waitFor(() => viewer.callsTo("ros2_stream_stop").length === 1, "the stop of the old session");
  await settle();
  assert.match(viewer.fieldMeta(), /Fields: 0 /, "a field of the old topic was added to /b");

  viewer.hold.length = 0;
  viewer.callsTo("ros2_stream_stop")[0].answer();
  await waitFor(() => viewer.selectedFields().includes("b_value"), "the field of /b");
  assert.match(viewer.fieldMeta(), /Fields: 1 \| Selected: 1/);
});

test("a double click on Start creates one session", async (t) => {
  const viewer = await openViewer(t, { hold: ["ros2_stream_start"] });
  await viewer.ready();
  viewer.click("Start");
  viewer.button("Start").click();
  await settle();
  assert.equal(viewer.callsTo("ros2_stream_start").length, 1);
});

test("auto-start plus a click creates one session", async (t) => {
  const viewer = await openViewer(t, { config: { autoStart: true }, hold: ["ros2_stream_start"] });
  await waitFor(() => viewer.callsTo("ros2_stream_start").length === 1, "the auto-start");
  viewer.click("Start");
  await settle();
  assert.equal(viewer.callsTo("ros2_stream_start").length, 1);

  viewer.callsTo("ros2_stream_start")[0].answer();
  await waitFor(() => viewer.callsTo("ros2_stream_next").length > 0, "the first poll");
  assert.equal(viewer.win.document.querySelector("main").className, "is-collapsed");
});

test("a failed start does not block the next one", async (t) => {
  let attempts = 0;
  const viewer = await openViewer(t, {
    tools: { ros2_stream_start: () => (++attempts === 1 ? { error: "no publisher" } : { session_id: "ok" }) },
  });
  await viewer.ready();
  viewer.click("Start");
  await waitFor(() => viewer.errorText() === "no publisher", "the start error");
  viewer.click("Start");
  await waitFor(() => viewer.callsTo("ros2_stream_next").length > 0, "the first poll");
  assert.equal(viewer.callsTo("ros2_stream_next")[0].args.session_id, "ok");
});

test("a view switched while the start is in flight replaces the session", async (t) => {
  const viewer = await openViewer(t, { hold: ["ros2_stream_start"] });
  await viewer.ready();
  viewer.click("Start");
  viewer.selectView("plot");
  await settle();

  viewer.hold.length = 0;
  viewer.callsTo("ros2_stream_start")[0].answer();
  await waitFor(() => viewer.sessions.length === 2, "the plot session");
  await settle();
  assert.deepEqual(viewer.sessions.map((s) => s.kind), ["image", "message"]);
  assert.deepEqual(viewer.stopped(), ["s1"]);
});

for (const [name, leave] of [
  ["unmount", (viewer) => viewer.unmount()],
  ["pagehide", (viewer) => viewer.pageEvent("pagehide")],
]) {
  test(`${name} stops the live session`, async (t) => {
    const viewer = await startedViewer(t);
    leave(viewer);
    await assertNoMorePolls(viewer);
    assert.deepEqual(viewer.stopped(), ["s1"]);
  });

  test(`${name} stops a paused session`, async (t) => {
    const viewer = await startedViewer(t);
    viewer.click("Pause");
    await settle();
    leave(viewer);
    await settle();
    assert.deepEqual(viewer.stopped(), ["s1"]);
  });

  test(`${name} with a start in flight stops the session it creates`, async (t) => {
    const viewer = await openViewer(t, { hold: ["ros2_stream_start"] });
    await viewer.ready();
    viewer.click("Start");
    leave(viewer);
    await settle();
    assert.deepEqual(viewer.stopped(), []);
    viewer.callsTo("ros2_stream_start")[0].answer();
    await waitFor(() => viewer.stopped().length === 1, "the stop");
    await settle();
    assert.deepEqual(viewer.stopped(), ["s1"]);
    assert.equal(viewer.callsTo("ros2_stream_next").length, 0);
  });

  test(`${name} during a restart does not start another session`, async (t) => {
    const viewer = await startedViewer(t, { topics: NUMBERS, config: { preferredKind: "plot" } });
    viewer.hold.push("ros2_stream_stop");
    viewer.selectTopic("/b");
    await waitFor(() => viewer.callsTo("ros2_stream_stop").length === 1, "the restart's stop");
    leave(viewer);
    await settle();
    for (const call of viewer.callsTo("ros2_stream_stop")) call.answer();
    await settle();
    assert.equal(viewer.callsTo("ros2_stream_start").length, 1);
  });
}

test("a page restored after pagehide shows a stopped viewer that can start again", async (t) => {
  const viewer = await startedViewer(t);
  viewer.pageEvent("pagehide", true);
  viewer.pageEvent("pageshow", true);
  await settle();
  assert.equal(viewer.button("Stop").disabled, true);
  viewer.click("Start");
  await waitFor(() => viewer.callsTo("ros2_stream_next").at(-1)?.args.session_id === "s2", "polls of s2");
  assert.deepEqual(viewer.stopped(), ["s1"]);
});

const CLOUD = { topic_name: "/points", topic_type: "sensor_msgs/msg/PointCloud2" };
const CAMERA = { topic_name: "/camera", topic_type: "sensor_msgs/msg/Image" };

const starts = (viewer) => viewer.callsTo("ros2_stream_start");
const polledSessions = (viewer) => viewer.callsTo("ros2_stream_next").map((c) => c.args.session_id);
const collapsed = (viewer) => viewer.win.document.querySelector("main").className === "is-collapsed";
const restore = (viewer) => {
  viewer.pageEvent("pagehide", true);
  viewer.pageEvent("pageshow", true);
};

/** A plot viewer streaming /a, with the restart to /b waiting for the stop of s1. */
async function restartingViewer(t) {
  const viewer = await startedViewer(t, { topics: NUMBERS, config: { preferredKind: "plot" } });
  viewer.hold.push("ros2_stream_stop");
  viewer.selectTopic("/b");
  await waitFor(() => viewer.callsTo("ros2_stream_stop").length === 1, "the restart's stop");
  return viewer;
}

test("a click between the start's answer and the re-render creates no second session", async (t) => {
  const viewer = await openViewer(t, { hold: ["ros2_stream_start"] });
  await viewer.ready();
  viewer.click("Start");
  starts(viewer)[0].answer();
  // Click at every step of the promise chain that handles the answer.
  for (let tick = 0; tick < 100; tick++) {
    await null;
    viewer.button("Start").click();
  }
  await settle();
  assert.equal(starts(viewer).length, 1);
});

test("a restart whose stop failed stops the old session again before it starts the new one", async (t) => {
  const viewer = await restartingViewer(t);
  viewer.hold.length = 0;
  viewer.callsTo("ros2_stream_stop")[0].fail("stop timed out");
  await waitFor(() => starts(viewer).length === 2, "the new session");
  await settle();
  const order = viewer.calls
    .filter((c) => c.name === "ros2_stream_stop" || c.name === "ros2_stream_start")
    .map((c) => (c.name === "ros2_stream_stop" ? `stop ${c.args.session_id}` : `start ${c.args.topic_name}`));
  assert.deepEqual(order, ["start /a", "stop s1", "stop s1", "start /b"]);
  assert.equal(polledSessions(viewer).at(-1), "s2");
});

test("a start from before pagehide stays dead on the restored page", async (t) => {
  const viewer = await openViewer(t, { hold: ["ros2_stream_start"] });
  await viewer.ready();
  viewer.click("Start");
  restore(viewer);
  await settle();
  starts(viewer)[0].answer();
  await settle();
  assert.deepEqual(viewer.stopped(), ["s1"]);
  assert.deepEqual(polledSessions(viewer), []);
  assert.equal(viewer.button("Stop").disabled, true);
});

test("a start from before pagehide that fails reports nothing on the restored page", async (t) => {
  const viewer = await openViewer(t, { hold: ["ros2_stream_start"] });
  await viewer.ready();
  viewer.click("Start");
  restore(viewer);
  await settle();
  starts(viewer)[0].fail("host timeout");
  await settle();
  assert.equal(viewer.errorText(), "");
});

test("on a restored page Start works before the old start has answered", async (t) => {
  const viewer = await openViewer(t, { hold: ["ros2_stream_start"] });
  await viewer.ready();
  viewer.click("Start");
  restore(viewer);
  await settle();
  viewer.click("Start");
  assert.equal(starts(viewer).length, 2);
  starts(viewer)[0].answer(); // the old one, late
  await settle();
  viewer.button("Start").click(); // the new one is still in flight
  assert.equal(starts(viewer).length, 2);
  starts(viewer)[1].answer();
  await waitFor(() => polledSessions(viewer).includes("s2"), "polls of s2");
  await settle();
  assert.deepEqual(viewer.stopped(), ["s1"]);
  assert.ok(!polledSessions(viewer).includes("s1"));
});

test("a restart from before pagehide starts nothing on the restored page", async (t) => {
  const viewer = await restartingViewer(t);
  restore(viewer);
  await settle();
  for (const call of viewer.callsTo("ros2_stream_stop")) call.answer();
  await settle();
  assert.equal(starts(viewer).length, 1);
});

test("the late stop of a restart from before pagehide leaves the next session alone", async (t) => {
  const viewer = await restartingViewer(t);
  restore(viewer);
  await settle();
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).includes("s2"), "polls of s2");
  for (const call of viewer.callsTo("ros2_stream_stop")) call.answer();
  await settle();
  assert.equal(starts(viewer).length, 2);
  assert.equal(viewer.button("Stop").disabled, false);
  viewer.hold.length = 0;
  viewer.click("Stop");
  await settle();
  assert.equal(viewer.stopped().at(-1), "s2");
});

test("the late failed stop of a restart from before pagehide shows nothing", async (t) => {
  const viewer = await restartingViewer(t);
  restore(viewer);
  await settle();
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).includes("s2"), "polls of s2");
  viewer.callsTo("ros2_stream_stop")[0].fail("stop timed out"); // the restart's stop of s1
  await settle();
  // Not errorText(): the plot controls have a status line of their own, here about the missing schema.
  assert.doesNotMatch(viewer.win.document.body.textContent, /stop timed out/);
});

test("an unanswered restart from before pagehide does not block the next restart", async (t) => {
  const viewer = await restartingViewer(t);
  restore(viewer);
  await settle();
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).includes("s2"), "polls of s2");
  viewer.selectTopic("/a");
  await waitFor(() => viewer.stopped().includes("s2"), "the stop of s2");
});

test("a poll loop from before pagehide does not go on beside the new one", async (t) => {
  const viewer = await openViewer(t, { hold: ["ros2_stream_next"] });
  await viewer.ready();
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).length === 1, "the poll of s1");
  restore(viewer);
  await settle();
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).includes("s2"), "the poll of s2");
  viewer.callsTo("ros2_stream_next")[0].answer();
  await settle();
  assert.deepEqual(polledSessions(viewer), ["s1", "s2"]);
});

test("a view without a compatible topic, chosen while the start is in flight, stops the session", async (t) => {
  const viewer = await openViewer(t, { hold: ["ros2_stream_start"] });
  await viewer.ready();
  viewer.click("Start");
  viewer.selectView("pointcloud");
  await settle();
  starts(viewer)[0].answer();
  await settle();
  assert.deepEqual(viewer.stopped(), ["s1"]);
  assert.deepEqual(polledSessions(viewer), []);
  assert.equal(starts(viewer).length, 1);
  assert.equal(viewer.button("Stop").disabled, true);
});

for (const delay of [150, 0]) {
  test(`a view with a topic of its own, chosen ${delay} ms before the start answers, gets its session`, async (t) => {
    const viewer = await openViewer(t, { topics: [CAMERA, CLOUD], hold: ["ros2_stream_start"] });
    await viewer.ready();
    viewer.click("Start");
    viewer.selectView("pointcloud");
    if (delay) await sleep(delay);
    else await null;
    viewer.hold.length = 0;
    starts(viewer)[0].answer();
    await waitFor(() => polledSessions(viewer).includes("s2"), "polls of s2");
    await settle();
    assert.deepEqual(viewer.sessions.map((s) => [s.topic, s.kind]), [["/camera", "image"], ["/points", "pointcloud"]]);
    assert.deepEqual(viewer.stopped(), ["s1"]);
    assert.ok(!polledSessions(viewer).includes("s1"));
    assert.equal(viewer.errorText(), "");
  });
}

for (const [name, late] of [
  ["error result", (call) => call.answer()],
  ["failed request", (call) => call.fail("Unknown session_id: s1")],
]) {
  test(`a late poll of a stopped session (${name}) does not touch the next one`, async (t) => {
    const viewer = await openViewer(t, {
      hold: ["ros2_stream_next"],
      tools: { ros2_stream_next: () => ({ error: "Unknown session_id: s1" }) },
    });
    await viewer.ready();
    viewer.click("Start");
    await waitFor(() => polledSessions(viewer).length === 1, "the poll of s1");
    restore(viewer);
    await settle();
    viewer.click("Start");
    await waitFor(() => polledSessions(viewer).includes("s2"), "the poll of s2");
    late(viewer.callsTo("ros2_stream_next")[0]);
    await settle();
    assert.deepEqual(viewer.stopped(), ["s1"]);
    assert.equal(viewer.errorText(), "");
    assert.equal(viewer.button("Stop").disabled, false);
  });
}

test("a view switched on a running stream restarts it with a topic of the new view", async (t) => {
  const viewer = await startedViewer(t, { topics: [CAMERA, CLOUD] });
  viewer.selectView("pointcloud");
  await waitFor(() => polledSessions(viewer).includes("s2"), "polls of s2");
  await settle();
  assert.deepEqual(viewer.sessions.map((s) => [s.topic, s.kind]), [["/camera", "image"], ["/points", "pointcloud"]]);
  assert.deepEqual(viewer.stopped(), ["s1"]);
  assert.equal(viewer.errorText(), "");
});

test("a click before the auto-start still collapses the panel", async (t) => {
  const viewer = await openViewer(t, {
    hold: ["ros2_viewer_config", "ros2_stream_start"],
    tools: { ros2_viewer_config: () => ({ autoStart: true }) },
  });
  await viewer.ready();
  viewer.click("Start");
  for (const call of viewer.callsTo("ros2_viewer_config")) call.answer();
  await settle();
  assert.equal(starts(viewer).length, 1);
  starts(viewer)[0].answer();
  await waitFor(() => collapsed(viewer), "the collapsed panel");
});

for (const [name, config, expected] of [
  ["a rejected auto-start", { autoStart: true }, "host timeout"],
  ["a refused auto-start", { autoStart: true }, "no publisher"],
]) {
  test(`${name} does not collapse the panel on the next manual start`, async (t) => {
    let attempts = 0;
    const viewer = await openViewer(t, {
      config,
      hold: ["ros2_stream_start"],
      tools: { ros2_stream_start: () => (++attempts === 1 ? { error: expected } : { session_id: "ok" }) },
    });
    await waitFor(() => starts(viewer).length === 1, "the auto-start");
    if (name.includes("rejected")) starts(viewer)[0].fail(expected);
    else starts(viewer)[0].answer();
    await waitFor(() => viewer.errorText() === expected, "the start error");
    await settle();
    viewer.click("Start");
    starts(viewer)[1].answer();
    await waitFor(() => polledSessions(viewer).includes("ok"), "the first poll");
    await settle();
    assert.equal(collapsed(viewer), false);
  });
}

test("nothing is auto-started while the page is hidden", async (t) => {
  const viewer = await openViewer(t, { config: { autoStart: true }, hold: ["ros2_topic_list"] });
  await waitFor(() => viewer.callsTo("ros2_topic_list").length === 1, "the topic list request");
  viewer.pageEvent("pagehide", true);
  viewer.callsTo("ros2_topic_list")[0].answer();
  await settle();
  assert.equal(starts(viewer).length, 0);
  viewer.pageEvent("pageshow", true);
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).includes("s1"), "polls of s1");
  assert.equal(collapsed(viewer), false);
});

/** Sessions the server was asked to create and not to stop. */
const liveSessions = (viewer) => viewer.sessions.map((s) => s.id).filter((id) => !viewer.stopped().includes(id));

/** Release every held request, then expect exactly one live session, the only one being polled. */
async function assertOnePolledSession(viewer) {
  viewer.hold.length = 0;
  for (const call of [...viewer.calls]) call.answer(); // a second answer to a call is ignored
  await settle();
  const live = liveSessions(viewer);
  assert.equal(live.length, 1, `live sessions: ${live}`);
  const before = polledSessions(viewer).length;
  await settle();
  assert.deepEqual([...new Set(polledSessions(viewer).slice(before))], live);
  assert.equal(viewer.button("Stop").disabled, false);
}

test("Stop during a restart is not followed by a new session", async (t) => {
  const viewer = await restartingViewer(t);
  viewer.click("Stop");
  await settle();
  viewer.hold.length = 0;
  for (const call of viewer.callsTo("ros2_stream_stop")) call.answer();
  await settle();
  assert.equal(starts(viewer).length, 1);
  assert.deepEqual(liveSessions(viewer), []);
  assert.equal(viewer.button("Stop").disabled, true);
});

test("Stop then Start while a restart's stop is slow leaves one polled session", async (t) => {
  const viewer = await restartingViewer(t);
  viewer.click("Stop");
  await settle();
  viewer.callsTo("ros2_stream_stop").at(-1).answer(); // the latest stop answers first
  await settle();
  viewer.button("Start").click();
  await settle();
  await assertOnePolledSession(viewer);
});

test("a poll error then Start while a restart's stop is slow leaves one polled session", async (t) => {
  const viewer = await openViewer(t, {
    topics: NUMBERS,
    config: { preferredKind: "plot" },
    hold: ["ros2_stream_next"],
    tools: {
      ros2_stream_next: (args) => (args.session_id === "s1" ? { error: "Unknown session_id: s1" } : {}),
    },
  });
  await viewer.ready();
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).length === 1, "the poll of s1");
  viewer.hold.push("ros2_stream_stop");
  viewer.selectTopic("/b");
  await waitFor(() => viewer.callsTo("ros2_stream_stop").length === 1, "the restart's stop");
  viewer.callsTo("ros2_stream_next")[0].answer();
  await settle();
  viewer.button("Start").click();
  await settle();
  await assertOnePolledSession(viewer);
});

test("a view left again for one without topics starts nothing later", async (t) => {
  const points = { topic_name: "/points", topic_type: "sensor_msgs/msg/PointCloud2" };
  const viewer = await openViewer(t, { topics: [NUMBERS[0], points], hold: ["ros2_stream_start"] });
  await waitFor(() => viewer.callsTo("ros2_topic_list").length === 1, "the topic list request");
  await settle();
  viewer.selectView("plot");
  await settle();
  viewer.click("Start");
  viewer.selectView("pointcloud");
  starts(viewer)[0].answer();
  await null;
  viewer.selectView("image"); // no image topic: nothing is wanted any more
  await settle();
  viewer.hold.length = 0;
  for (const call of starts(viewer)) call.answer();
  await settle();
  const started = starts(viewer).length;
  viewer.selectView("plot");
  await settle();
  assert.equal(starts(viewer).length, started);
  assert.deepEqual(liveSessions(viewer), []);
  assert.equal(viewer.button("Stop").disabled, true);
});

test("a view switched away and back before the start answers keeps streaming", async (t) => {
  const viewer = await openViewer(t, { topics: [CAMERA, CLOUD], hold: ["ros2_stream_start"] });
  await viewer.ready();
  viewer.click("Start");
  viewer.selectView("pointcloud");
  await settle();
  viewer.selectView("image");
  await null;
  starts(viewer)[0].answer();
  await settle();
  await assertOnePolledSession(viewer);
  assert.equal(viewer.sessions.find((s) => s.id === liveSessions(viewer)[0]).topic, "/camera");
});

test("Stop wins over a start in flight", async (t) => {
  const viewer = await openViewer(t, { hold: ["ros2_stream_start"] });
  await viewer.ready();
  viewer.click("Start");
  await settle();
  viewer.click("Stop");
  starts(viewer)[0].answer();
  await settle();
  assert.equal(starts(viewer).length, 1);
  assert.deepEqual(viewer.stopped(), ["s1"]);
  assert.deepEqual(polledSessions(viewer), []);
  assert.equal(viewer.button("Stop").disabled, true);
});

test("a stop that fails is tried once more, then the viewer shows the error and is stopped", async (t) => {
  const viewer = await startedViewer(t, { hold: ["ros2_stream_stop"] });
  viewer.click("Stop");
  viewer.callsTo("ros2_stream_stop")[0].fail("stop timed out");
  await waitFor(() => viewer.callsTo("ros2_stream_stop").length === 2, "the second stop");
  viewer.callsTo("ros2_stream_stop")[1].fail("stop timed out");
  await assertNoMorePolls(viewer);
  assert.deepEqual(viewer.stopped(), ["s1", "s1"]);
  assert.equal(viewer.errorText(), "stop timed out");
  assert.equal(viewer.button("Stop").disabled, true);
  assert.equal(viewer.button("Start").disabled, false);
});

test("a view the user chose is not overridden by the configured topic and kind", async (t) => {
  const viewer = await startedViewer(t, {
    topics: [CAMERA, CLOUD],
    config: { preferredKind: "image", topicName: "/camera" },
  });
  viewer.selectView("pointcloud");
  await settle();
  await settle();
  await assertOnePolledSession(viewer);
  assert.equal(viewer.sessions.find((s) => s.id === liveSessions(viewer)[0]).topic, "/points");
  assert.equal(viewer.errorText(), "");
});

test("a configured topic the view cannot show leaves the selection settled", async (t) => {
  const viewer = await openViewer(t, { topics: [CAMERA, NUMBERS[0]], config: { topicName: "/a" } });
  await viewer.ready();
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).includes("s1"), "polls of s1");
  await settle();
  await assertOnePolledSession(viewer);
  assert.equal(viewer.sessions[0].topic, "/camera");
});

test("a configured kind that contradicts the configured topic leaves the selection settled", async (t) => {
  const viewer = await openViewer(t, {
    topics: [CAMERA, CLOUD],
    config: { preferredKind: "image", topicName: "/points" },
  });
  await viewer.ready();
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).includes("s1"), "polls of s1");
  await settle();
  await assertOnePolledSession(viewer);
  assert.equal(viewer.sessions[0].topic, "/camera");
});

test("a topic refresh that lists nothing leaves a running stream alone", async (t) => {
  let refreshes = 0;
  const viewer = await startedViewer(t, { tools: { ros2_topic_list: () => (++refreshes === 1 ? [CAMERA] : []) } });
  viewer.click("Refresh topics");
  await settle();
  assert.deepEqual(viewer.stopped(), []);
  assert.equal(viewer.button("Stop").disabled, false);
});

test("a frame that was asked for before Pause does not change the paused view", async (t) => {
  const viewer = await startedViewer(t, {
    tools: { ros2_stream_next: () => ({ available: true, seq: 1, data: "AAAA", mimeType: "image/png" }) },
    hold: ["ros2_stream_next"],
  });
  await waitFor(() => viewer.callsTo("ros2_stream_next").length === 1, "the first poll");
  viewer.click("Pause");
  await settle();
  viewer.callsTo("ros2_stream_next")[0].answer();
  await settle();
  assert.equal(viewer.win.document.querySelector("img[src^='data:']"), null);
  viewer.click("Resume");
  await waitFor(() => viewer.callsTo("ros2_stream_next").length === 2, "the poll after Resume");
  assert.equal(viewer.callsTo("ros2_stream_next")[1].args.after_seq, 0, "the dropped frame must be asked for again");
});
