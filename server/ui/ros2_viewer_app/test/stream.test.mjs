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
