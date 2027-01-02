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
import { openViewer, settle, toolResult, waitFor } from "./harness.mjs";

const FORGED = toolResult([{ topic_name: "/forged", topic_type: "sensor_msgs/msg/Image" }]);
const fastTimeout = (win) => {
  const real = win.setTimeout.bind(win);
  win.setTimeout = (fn, ms, ...rest) => real(fn, ms === 8000 ? 60 : ms, ...rest);
};

async function checkIgnored(t, inject, thenAnswer = true) {
  const v = await openViewer(t, { hold: ["ros2_topic_list"] });
  await v.waitCall("ros2_topic_list");
  const req = v.callsTo("ros2_topic_list")[0];
  inject(v, req);
  await settle();
  assert.deepEqual(v.topicOptions(), [""]);
  if (thenAnswer) {
    req.answer();
    await waitFor(() => v.topicOptions().includes("/camera"), "host answer");
  }
}

test("ignores reply from another window, detached null source, or host request reusing id", async (t) => {
  await checkIgnored(t, (v, req) => {
    const frame = v.win.document.createElement("iframe");
    v.win.document.documentElement.appendChild(frame);
    v.post({ jsonrpc: "2.0", id: req.id, result: FORGED }, frame.contentWindow);
  });
  await checkIgnored(t, (v, req) => {
    Object.defineProperty(v.win, "parent", { value: null, configurable: true });
    v.post({ jsonrpc: "2.0", id: req.id, result: FORGED }, null);
  }, false);
  await checkIgnored(t, (v, req) => v.post({ jsonrpc: "2.0", id: req.id, method: "ping" }));
});

test("top window ignores its own request and accepts its own reply", async (t) => {
  const timedOut = await openViewer(t, { top: true, tools: { ros2_topic_list: () => [] }, hold: ["ros2_topic_list"], setup: fastTimeout });
  await waitFor(() => timedOut.errorText() === "Timeout waiting for host response.", "timeout");
  const ok = await openViewer(t, { top: true });
  await ok.ready();
  assert.equal(ok.errorText(), "");
});

test("custom host bridge timeout does not block retry", async (t) => {
  let starts = 0;
  const v = await openViewer(t, {
    setup(win) {
      fastTimeout(win);
      win.mcp = {
        callTool: async ({ name }) =>
          name === "ros2_stream_start" ? (++starts === 1 ? new Promise(() => {}) : toolResult({ session_id: "s2" }))
          : name === "ros2_topic_list" ? toolResult([{ topic_name: "/camera", topic_type: "sensor_msgs/msg/Image" }])
          : toolResult({ available: false }),
      };
    },
  });
  await v.ready();
  v.click("Start");
  await waitFor(() => v.errorText() === "Timeout waiting for host response.", "start timeout");
  v.click("Start");
  await waitFor(() => starts === 2, "second start");
});
