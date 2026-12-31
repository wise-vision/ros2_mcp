/*
 * Copyright (C) 2026 wisevision
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

import assert from "node:assert/strict";
import { test } from "node:test";
import { openViewer, settle, startedViewer, waitFor } from "./harness.mjs";

const CAMERA = { topic_name: "/camera", topic_type: "sensor_msgs/msg/Image" };
const CLOUD = { topic_name: "/points", topic_type: "sensor_msgs/msg/PointCloud2" };
const NUMBERS = [
  { topic_name: "/a", topic_type: "std_msgs/msg/Float64" },
  { topic_name: "/b", topic_type: "std_msgs/msg/Float64" },
];

async function starting(t, opts = {}) {
  const v = await openViewer(t, { hold: ["ros2_stream_start"], ...opts });
  await v.ready();
  v.click("Start");
  return v;
}

async function assertNoMorePolls(v) {
  await settle();
  const n = v.polled().length;
  await settle();
  assert.equal(v.polled().length, n, "poll loop still running");
}

async function assertOnePolledSession(v) {
  await settle();
  const live = v.sessions.map((s) => s.id).filter((id) => !v.stopped().includes(id));
  assert.equal(live.length, 1, `live sessions: ${live}`);
  const before = v.polled().length;
  await settle();
  assert.deepEqual([...new Set(v.polled().slice(before))], live);
  assert.equal(v.button("Stop").disabled, false);
}

test("topic switch ignores old session fields and collects new topic fields", async (t) => {
  let seq = 0;
  const v = await openViewer(t, {
    topics: NUMBERS,
    config: { preferredKind: "plot" },
    tools: {
      ros2_stream_next: (args, sessions) => {
        const { topic } = sessions.find((s) => s.id === args.session_id);
        return { available: true, seq: ++seq, message: { [`${topic.slice(1)}_value`]: seq } };
      },
    },
  });
  const fields = () => [...v.win.document.querySelectorAll(".field-name")].map((e) => e.textContent);
  const meta = () => v.win.document.querySelector(".field-meta")?.textContent ?? "";
  await v.ready();
  v.click("Start");
  await waitFor(() => fields().includes("a_value"), "field of /a");

  v.hold.push("ros2_stream_stop");
  v.selectTopic("/b");
  await v.waitCall("ros2_stream_stop");
  await settle();
  assert.match(meta(), /Fields: 0 /);

  v.hold.length = 0;
  v.callsTo("ros2_stream_stop")[0].answer();
  await waitFor(() => fields().includes("b_value"), "field of /b");
  assert.match(meta(), /Fields: 1 \| Selected: 1/);
});

test("switching view while start is in flight replaces or stops the session", async (t) => {
  const plot = await starting(t);
  plot.selectView("plot");
  await settle();
  plot.hold.length = 0;
  plot.callsTo("ros2_stream_start")[0].answer();
  await waitFor(() => plot.sessions.length === 2, "plot session");
  await settle();
  assert.deepEqual(plot.sessions.map((s) => s.kind), ["image", "message"]);
  assert.deepEqual(plot.stopped(), ["s1"]);

  const none = await starting(t);
  none.selectView("pointcloud");
  await settle();
  none.callsTo("ros2_stream_start")[0].answer();
  await settle();
  assert.deepEqual(none.stopped(), ["s1"]);
  assert.deepEqual(none.polled(), []);
  assert.equal(none.callsTo("ros2_stream_start").length, 1);
  assert.equal(none.button("Stop").disabled, true);

  const cloud = await starting(t, { topics: [CAMERA, CLOUD] });
  cloud.selectView("pointcloud");
  await null;
  cloud.hold.length = 0;
  cloud.callsTo("ros2_stream_start")[0].answer();
  await waitFor(() => cloud.polled().includes("s2"), "polls of s2");
  await settle();
  assert.deepEqual(cloud.sessions.map((s) => [s.topic, s.kind]), [["/camera", "image"], ["/points", "pointcloud"]]);
  assert.deepEqual(cloud.stopped(), ["s1"]);
  assert.ok(!cloud.polled().includes("s1"));
  assert.equal(cloud.errorText(), "");
});

test("unmount and pagehide stop the session; restored page starts fresh without stale errors", async (t) => {
  const unmounted = await startedViewer(t);
  unmounted.win.__unmountViewer();
  await assertNoMorePolls(unmounted);
  assert.deepEqual(unmounted.stopped(), ["s1"]);

  const restored = await startedViewer(t);
  restored.restore();
  await settle();
  assert.equal(restored.button("Stop").disabled, true);
  restored.click("Start");
  await waitFor(() => restored.polled().at(-1) === "s2", "polls of s2");
  assert.deepEqual(restored.stopped(), ["s1"]);

  const startFail = await starting(t);
  startFail.restore();
  await settle();
  startFail.callsTo("ros2_stream_start")[0].fail("host timeout");
  await settle();
  assert.equal(startFail.errorText(), "");

  const stopFail = await startedViewer(t, { topics: NUMBERS, config: { preferredKind: "plot" } });
  stopFail.hold.push("ros2_stream_stop");
  stopFail.selectTopic("/b");
  await stopFail.waitCall("ros2_stream_stop");
  stopFail.restore();
  await settle();
  stopFail.click("Start");
  await waitFor(() => stopFail.polled().includes("s2"), "polls of s2");
  stopFail.callsTo("ros2_stream_stop")[0].fail("stop timed out");
  await stopFail.waitCall("ros2_stream_stop", 2);
  stopFail.callsTo("ros2_stream_stop")[1].fail("stop timed out");
  await settle();
  assert.doesNotMatch(stopFail.win.document.body.textContent, /stop timed out/);
});

test("late poll of stopped session does not touch the next session", async (t) => {
  for (const finish of [(c) => c.answer(), (c) => c.fail("Unknown session_id: s1")]) {
    const v = await openViewer(t, {
      hold: ["ros2_stream_next"],
      tools: { ros2_stream_next: () => ({ error: "Unknown session_id: s1" }) },
    });
    await v.ready();
    v.click("Start");
    await v.waitCall("ros2_stream_next");
    v.restore();
    await settle();
    v.click("Start");
    await waitFor(() => v.polled().includes("s2"), "poll of s2");
    finish(v.callsTo("ros2_stream_next")[0]);
    await settle();
    assert.deepEqual(v.stopped(), ["s1"]);
    assert.equal(v.errorText(), "");
    assert.equal(v.button("Stop").disabled, false);
  }
});

test("auto-start deduplicates clicks, respects hidden page, and clears collapse on failure", async (t) => {
  const auto = await openViewer(t, { config: { autoStart: true }, hold: ["ros2_stream_start"] });
  await auto.waitCall("ros2_stream_start");
  auto.click("Start");
  await settle();
  assert.equal(auto.callsTo("ros2_stream_start").length, 1);
  auto.callsTo("ros2_stream_start")[0].answer();
  await auto.waitCall("ros2_stream_next");
  assert.equal(auto.collapsed(), true);

  const remote = await starting(t, {
    hold: ["ros2_viewer_config", "ros2_stream_start"],
    tools: { ros2_viewer_config: () => ({ autoStart: true }) },
  });
  for (const c of remote.callsTo("ros2_viewer_config")) c.answer();
  await settle();
  assert.equal(remote.callsTo("ros2_stream_start").length, 1);
  remote.callsTo("ros2_stream_start")[0].answer();
  await waitFor(() => remote.collapsed(), "collapsed panel");

  let attempts = 0;
  const refused = await openViewer(t, {
    config: { autoStart: true },
    tools: { ros2_stream_start: () => (++attempts === 1 ? { error: "no publisher" } : { session_id: "ok" }) },
  });
  await waitFor(() => refused.errorText() === "no publisher", "start error");
  await settle();
  refused.click("Start");
  await waitFor(() => refused.polled().includes("ok"), "poll of ok");
  await settle();
  assert.equal(refused.collapsed(), false);

  const hidden = await openViewer(t, { config: { autoStart: true }, hold: ["ros2_topic_list"] });
  await hidden.waitCall("ros2_topic_list");
  hidden.pageEvent("pagehide", true);
  hidden.callsTo("ros2_topic_list")[0].answer();
  await settle();
  assert.equal(hidden.callsTo("ros2_stream_start").length, 0);
  hidden.pageEvent("pageshow", true);
  hidden.click("Start");
  await waitFor(() => hidden.polled().includes("s1"), "polls of s1");
  assert.equal(hidden.collapsed(), false);
});

test("failed stop retries once, then reports error and stops", async (t) => {
  const v = await startedViewer(t, { hold: ["ros2_stream_stop"] });
  v.click("Stop");
  v.callsTo("ros2_stream_stop")[0].fail("stop timed out");
  await v.waitCall("ros2_stream_stop", 2);
  v.callsTo("ros2_stream_stop")[1].fail("stop timed out");
  await assertNoMorePolls(v);
  assert.deepEqual(v.stopped(), ["s1", "s1"]);
  assert.equal(v.errorText(), "stop timed out");
  assert.equal(v.button("Stop").disabled, true);
  assert.equal(v.button("Start").disabled, false);
});

test("user view choice, mismatched configs, and empty topic refresh keep stream consistent", async (t) => {
  const v = await startedViewer(t, { topics: [CAMERA, CLOUD], config: { preferredKind: "image", topicName: "/camera" } });
  v.selectView("pointcloud");
  await waitFor(() => v.polled().includes("s2"), "polls of s2");
  await assertOnePolledSession(v);
  assert.deepEqual(v.sessions.map((s) => s.topic), ["/camera", "/points"]);
  assert.equal(v.errorText(), "");

  for (const [other, config] of [[NUMBERS[0], { topicName: "/a" }], [CLOUD, { preferredKind: "image", topicName: "/points" }]]) {
    const settled = await startedViewer(t, { topics: [CAMERA, other], config });
    await assertOnePolledSession(settled);
    assert.deepEqual(settled.sessions.map((s) => s.topic), ["/camera"]);
  }

  let n = 0;
  const empty = await startedViewer(t, { tools: { ros2_topic_list: () => (++n === 1 ? [CAMERA] : []) } });
  empty.click("Refresh topics");
  await settle();
  assert.deepEqual(empty.topicOptions(), [""]);
  assert.deepEqual(empty.stopped(), []);
  assert.equal(empty.button("Stop").disabled, false);
});

test("in-flight frame arriving while paused is ignored and re-requested on Resume", async (t) => {
  const v = await startedViewer(t, {
    tools: { ros2_stream_next: () => ({ available: true, seq: 1, data: "AAAA", mimeType: "image/png" }) },
    hold: ["ros2_stream_next"],
  });
  await v.waitCall("ros2_stream_next");
  v.click("Pause");
  await settle();
  v.callsTo("ros2_stream_next")[0].answer();
  await settle();
  assert.equal(v.win.document.querySelector("img[src^='data:']"), null);
  v.click("Resume");
  await v.waitCall("ros2_stream_next", 2);
  assert.equal(v.callsTo("ros2_stream_next")[1].args.after_seq, 0);
});
