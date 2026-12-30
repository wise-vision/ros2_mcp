/*
 * Copyright (C) 2025 wisevision
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

// Runs the real app (src/app.tsx, bundled like build.mjs does) in jsdom, against a fake MCP host that answers
// `tools/call` over postMessage.

import assert from "node:assert/strict";
import { fileURLToPath } from "node:url";
import { build } from "esbuild";
import { JSDOM, VirtualConsole } from "jsdom";

const bundle = await build({
  stdin: {
    // The app never unmounts itself; the extra export lets a test do it with the app's own preact.
    contents: `
      import "./app.tsx";
      import { render } from "preact";
      globalThis.__unmountViewer = () => render(null, document.body);
    `,
    resolveDir: fileURLToPath(new URL("../src", import.meta.url)),
    loader: "tsx",
  },
  bundle: true,
  write: false,
  platform: "browser",
  format: "iife",
  target: ["es2020"],
  jsx: "automatic",
  jsxImportSource: "preact",
  plugins: [
    {
      // jsdom has no WebGL: the 3D point cloud view is the one part of the app that is left out.
      name: "no-webgl",
      setup(build) {
        build.onResolve({ filter: /^\.\/PointCloudViewer3D$/ }, (args) => ({ path: args.path, namespace: "stub" }));
        build.onLoad({ filter: /.*/, namespace: "stub" }, () => ({
          contents: "export function PointCloudViewer3D() { return null; }",
        }));
      },
    },
  ],
});
const appJs = bundle.outputFiles[0].text;

export const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

export async function waitFor(check, what, timeoutMs = 2000) {
  const end = Date.now() + timeoutMs;
  while (!check()) {
    if (Date.now() > end) assert.fail(`timed out waiting for ${what}`);
    await sleep(5);
  }
}

/** Long enough for preact's deferred effects and several poll round trips. */
export const settle = () => sleep(150);

const IMAGE = "sensor_msgs/msg/Image";

export const toolResult = (value) => ({ content: [{ type: "text", text: JSON.stringify(value) }] });

/**
 * Open the viewer.
 *
 * `tools` overrides the host's answer per tool: `(args, sessions) => value`. `hold` lists tools whose calls stay
 * unanswered until the test calls `call.answer()`. With `top: true` the app is the top window (no host above it).
 */
export async function openViewer(t, { topics, config, tools = {}, hold = [], top = false, setup } = {}) {
  const virtualConsole = new VirtualConsole(); // jsdom's "not implemented" noise
  const dom = new JSDOM(top ? "<!doctype html><body></body>" : "<!doctype html><iframe></iframe>", {
    runScripts: "outside-only",
    pretendToBeVisual: true,
    virtualConsole,
  });
  const host = dom.window;
  const win = top ? host : host.document.querySelector("iframe").contentWindow;
  const errors = [];
  virtualConsole.on("jsdomError", (error) => {
    if (!/Not implemented/.test(error.message)) errors.push(error);
  });

  win.ResizeObserver = class {
    observe() {}
    disconnect() {}
  };
  win.HTMLCanvasElement.prototype.getContext = () => null;

  const calls = [];
  const sessions = [];
  const topicList = topics ?? [{ topic_name: "/camera", topic_type: IMAGE }];
  const defaults = {
    ros2_topic_list: () => topicList,
    ros2_viewer_config: () => ({}),
    ros2_get_message_fields: () => ({ error: "no schema" }),
    ros2_stream_start: (args) => {
      const id = `s${sessions.length + 1}`;
      sessions.push({ id, topic: args.topic_name, kind: args.kind });
      return { session_id: id };
    },
    ros2_stream_next: () => ({ available: false }),
    ros2_stream_stop: () => ({ success: true }),
  };

  const post = (data, source = host) => {
    if (win.closed) return;
    win.dispatchEvent(new win.MessageEvent("message", { data, source }));
  };

  const receive = (message) => {
    if (message?.method !== "tools/call") return;
    const { name, arguments: args } = message.params;
    const call = { name, args: { ...args }, id: message.id };
    const value = (tools[name] ?? defaults[name])(call.args, sessions);
    call.answer = () => post({ jsonrpc: "2.0", id: call.id, result: toolResult(value) });
    call.fail = (message) => post({ jsonrpc: "2.0", id: call.id, error: { message } });
    calls.push(call);
    if (!hold.includes(name)) setTimeout(call.answer, 1);
  };

  if (top) {
    // As a browser does it: the message comes back to the same window, with that window as its source.
    // (jsdom's own postMessage leaves `source` null.)
    win.postMessage = (data) => {
      setTimeout(() => {
        post(data, win);
        receive(data);
      }, 1);
    };
  } else {
    host.postMessage = receive;
  }

  if (config) win.__ROS2_VIEWER_CONFIG__ = config;
  setup?.(win);
  win.eval(appJs);

  const $ = (selector) => win.document.querySelector(selector);
  const button = (label) =>
    [...win.document.querySelectorAll("button")].find((b) => b.textContent.trim() === label);
  const selects = () => win.document.querySelectorAll("select"); // 0: view, 1: topic
  const change = (select, value) => {
    select.value = value;
    assert.equal(select.value, value, `no option ${value}`);
    select.dispatchEvent(new win.Event("change", { bubbles: true }));
  };

  const viewer = {
    win,
    post,
    calls,
    sessions,
    hold,
    button,
    callsTo: (name) => calls.filter((c) => c.name === name),
    stopped: () => calls.filter((c) => c.name === "ros2_stream_stop").map((c) => c.args.session_id),
    topicOptions: () => [...(selects()[1]?.options ?? [])].map((o) => o.value),
    errorText: () => $(".status")?.textContent ?? "",
    fieldMeta: () => $(".field-meta")?.textContent ?? "",
    selectedFields: () => [...win.document.querySelectorAll(".field-name")].map((e) => e.textContent),
    selectTopic: (name) => change(selects()[1], name),
    selectView: (mode) => change(selects()[0], mode),
    click(label) {
      const b = button(label);
      assert.ok(b && !b.disabled, `button ${label} is not clickable`);
      b.click();
    },
    unmount: () => win.__unmountViewer(),
    pageEvent: (type, persisted = false) =>
      win.dispatchEvent(new win.PageTransitionEvent(type, { persisted })),
    async ready() {
      await waitFor(() => viewer.topicOptions().includes(topicList[0].topic_name), "the topic list");
      await settle();
    },
  };

  t.after(() => {
    win.__unmountViewer();
    host.close();
    assert.deepEqual(errors, [], "uncaught errors in the app");
  });
  return viewer;
}
