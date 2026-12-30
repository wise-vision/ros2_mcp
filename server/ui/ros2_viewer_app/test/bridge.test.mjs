/*
 * Copyright (C) 2025 wisevision
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

// Which messages the bridge takes as the answer to a `tools/call`.

import assert from "node:assert/strict";
import { test } from "node:test";
import { openViewer, settle, toolResult, waitFor } from "./harness.mjs";

const FORGED = toolResult([{ topic_name: "/forged", topic_type: "sensor_msgs/msg/Image" }]);

async function pendingTopicList(t, options) {
  const viewer = await openViewer(t, { hold: ["ros2_topic_list"], ...options });
  await waitFor(() => viewer.callsTo("ros2_topic_list").length === 1, "the topic list request");
  return { viewer, request: viewer.callsTo("ros2_topic_list")[0] };
}

async function assertOnlyTheHostAnswerCounts(viewer, request) {
  await settle();
  assert.deepEqual(viewer.topicOptions(), [""], "the forged answer was applied");
  request.answer();
  await waitFor(() => viewer.topicOptions().includes("/camera"), "the host's answer");
}

test("a reply posted by another window is ignored", async (t) => {
  const { viewer, request } = await pendingTopicList(t);
  const frame = viewer.win.document.createElement("iframe");
  viewer.win.document.documentElement.appendChild(frame);
  viewer.post({ jsonrpc: "2.0", id: request.id, result: FORGED }, frame.contentWindow);
  await assertOnlyTheHostAnswerCounts(viewer, request);
});

test("a reply without a source window is ignored", async (t) => {
  const { viewer, request } = await pendingTopicList(t);
  viewer.post({ jsonrpc: "2.0", id: request.id, result: FORGED }, null);
  await assertOnlyTheHostAnswerCounts(viewer, request);
});

test("a detached app (no parent window) does not take a reply without a source", async (t) => {
  const { viewer, request } = await pendingTopicList(t);
  Object.defineProperty(viewer.win, "parent", { value: null, configurable: true });
  viewer.post({ jsonrpc: "2.0", id: request.id, result: FORGED }, null);
  await settle();
  assert.deepEqual(viewer.topicOptions(), [""], "the forged answer was applied");
});

test("a request from the host that reuses a pending id is not taken as the reply", async (t) => {
  const { viewer, request } = await pendingTopicList(t);
  viewer.post({ jsonrpc: "2.0", id: request.id, method: "ping" });
  await settle();
  request.answer();
  await waitFor(() => viewer.topicOptions().includes("/camera"), "the host's answer");
});

test("top window: the app's own request is not taken as its answer", async (t) => {
  const viewer = await openViewer(t, {
    top: true,
    tools: { ros2_topic_list: () => [] },
    hold: ["ros2_topic_list"],
    // Do not wait out the real 8 s request timeout.
    setup(win) {
      const setTimeoutInWindow = win.setTimeout.bind(win);
      win.setTimeout = (fn, ms, ...rest) => setTimeoutInWindow(fn, ms === 8000 ? 100 : ms, ...rest);
    },
  });
  await waitFor(() => viewer.errorText() === "Timeout waiting for host response.", "the timeout");
});

test("top window: a reply from the same window is still accepted", async (t) => {
  const viewer = await openViewer(t, { top: true });
  await viewer.ready();
  assert.equal(viewer.errorText(), "");
});

test("a host that offers its own bridge and never answers does not block the viewer", async (t) => {
  let starts = 0;
  const viewer = await openViewer(t, {
    setup: (win) => {
      const realTimeout = win.setTimeout.bind(win);
      win.setTimeout = (run, ms) => realTimeout(run, ms === 8000 ? 60 : ms); // the bridge's own limit, sooner
      win.mcp = {
        callTool: async ({ name }) => {
          if (name === "ros2_stream_start") return ++starts === 1 ? new Promise(() => {}) : toolResult({ session_id: "s2" });
          if (name === "ros2_topic_list")
            return toolResult([{ topic_name: "/camera", topic_type: "sensor_msgs/msg/Image" }]);
          return toolResult({ available: false });
        },
      };
    },
  });
  await viewer.ready();
  viewer.click("Start");
  await settle();
  assert.equal(viewer.button("Start").disabled, false, "the viewer still waits for the lost start");
  viewer.click("Start");
  await waitFor(() => starts === 2, "the second start");
});
