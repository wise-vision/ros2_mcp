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
import { openViewer, settle, waitFor } from "./harness.mjs";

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

test("unmount stops the live session", async (t) => {
  const viewer = await startedViewer(t);
  viewer.unmount();
  await assertNoMorePolls(viewer);
  assert.deepEqual(viewer.stopped(), ["s1"]);
});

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

test("the late failed stop of a restart from before pagehide shows nothing", async (t) => {
  const viewer = await startedViewer(t, { topics: NUMBERS, config: { preferredKind: "plot" } });
  const stops = () => viewer.callsTo("ros2_stream_stop");
  viewer.hold.push("ros2_stream_stop");
  viewer.selectTopic("/b");
  await waitFor(() => stops().length === 1, "the restart's stop");
  restore(viewer);
  await settle();
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).includes("s2"), "polls of s2");
  stops()[0].fail("stop timed out"); // the restart's stop of s1, then its second try
  await waitFor(() => stops().length === 2, "the second try");
  stops()[1].fail("stop timed out");
  await settle();
  // Not errorText(): the plot controls have a status line of their own, here about the missing schema.
  assert.doesNotMatch(viewer.win.document.body.textContent, /stop timed out/);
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

test("a view with a topic of its own, chosen just before the start answers, gets its session", async (t) => {
  const viewer = await openViewer(t, { topics: [CAMERA, CLOUD], hold: ["ros2_stream_start"] });
  await viewer.ready();
  viewer.click("Start");
  viewer.selectView("pointcloud");
  await null;
  viewer.hold.length = 0;
  starts(viewer)[0].answer();
  await waitFor(() => polledSessions(viewer).includes("s2"), "polls of s2");
  await settle();
  assert.deepEqual(viewer.sessions.map((s) => [s.topic, s.kind]), [["/camera", "image"], ["/points", "pointcloud"]]);
  assert.deepEqual(viewer.stopped(), ["s1"]);
  assert.ok(!polledSessions(viewer).includes("s1"));
  assert.equal(viewer.errorText(), "");
});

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

test("a refused auto-start does not collapse the panel on the next manual start", async (t) => {
  let attempts = 0;
  const viewer = await openViewer(t, {
    config: { autoStart: true },
    tools: { ros2_stream_start: () => (++attempts === 1 ? { error: "no publisher" } : { session_id: "ok" }) },
  });
  await waitFor(() => viewer.errorText() === "no publisher", "the start error");
  await settle();
  viewer.click("Start");
  await waitFor(() => polledSessions(viewer).includes("ok"), "the first poll");
  await settle();
  assert.equal(collapsed(viewer), false);
});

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

/** Exactly one session the server was not asked to stop, and it is the only one being polled. */
async function assertOnePolledSession(viewer) {
  await settle();
  const live = viewer.sessions.map((s) => s.id).filter((id) => !viewer.stopped().includes(id));
  assert.equal(live.length, 1, `live sessions: ${live}`);
  const before = polledSessions(viewer).length;
  await settle();
  assert.deepEqual([...new Set(polledSessions(viewer).slice(before))], live);
  assert.equal(viewer.button("Stop").disabled, false);
}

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
  await waitFor(() => polledSessions(viewer).includes("s2"), "polls of s2");
  await assertOnePolledSession(viewer);
  assert.deepEqual(viewer.sessions.map((s) => s.topic), ["/camera", "/points"]);
  assert.equal(viewer.errorText(), "");
});

for (const [name, other, config] of [
  ["a configured topic the view cannot show", NUMBERS[0], { topicName: "/a" }],
  ["a configured kind that contradicts the configured topic", CLOUD, { preferredKind: "image", topicName: "/points" }],
]) {
  test(`${name} leaves the selection settled`, async (t) => {
    const viewer = await startedViewer(t, { topics: [CAMERA, other], config });
    await assertOnePolledSession(viewer);
    assert.deepEqual(viewer.sessions.map((s) => s.topic), ["/camera"]);
  });
}

test("a topic refresh that lists nothing leaves a running stream alone", async (t) => {
  let refreshes = 0;
  const viewer = await startedViewer(t, { tools: { ros2_topic_list: () => (++refreshes === 1 ? [CAMERA] : []) } });
  viewer.click("Refresh topics");
  await settle();
  assert.deepEqual(viewer.topicOptions(), [""], "the empty list was not applied");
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
