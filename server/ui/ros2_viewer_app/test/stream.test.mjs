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
