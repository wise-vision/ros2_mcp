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
import { fileURLToPath } from "node:url";
import { build } from "esbuild";
import { JSDOM, VirtualConsole } from "jsdom";

const appJs = (
  await build({
    stdin: {
      contents: `import "./app.tsx"; import { render } from "preact"; globalThis.__unmountViewer = () => render(null, document.body);`,
      resolveDir: fileURLToPath(new URL("../src", import.meta.url)),
      loader: "tsx",
    },
    bundle: true, write: false, platform: "browser", format: "iife", target: ["es2020"],
    jsx: "automatic", jsxImportSource: "preact",
    plugins: [{
      // jsdom has no WebGL.
      name: "no-webgl",
      setup(b) {
        b.onResolve({ filter: /^\.\/PointCloudViewer3D$/ }, (a) => ({ path: a.path, namespace: "stub" }));
        b.onLoad({ filter: /.*/, namespace: "stub" }, () => ({ contents: "export function PointCloudViewer3D() { return null; }" }));
      },
    }],
  })
).outputFiles[0].text;

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
export const settle = () => sleep(150);
export const toolResult = (v) => ({ content: [{ type: "text", text: JSON.stringify(v) }] });

export async function waitFor(check, what, timeoutMs = 2000) {
  const end = Date.now() + timeoutMs;
  while (!check()) {
    if (Date.now() > end) assert.fail(`timed out waiting for ${what}`);
    await sleep(5);
  }
}

export async function openViewer(t, { topics, config, tools = {}, hold = [], top = false, setup } = {}) {
  const virtualConsole = new VirtualConsole();
  const dom = new JSDOM(top ? "<!doctype html><body></body>" : "<!doctype html><iframe></iframe>", {
    runScripts: "outside-only", pretendToBeVisual: true, virtualConsole,
  });
  const host = dom.window;
  const win = top ? host : host.document.querySelector("iframe").contentWindow;
  const errors = [];
  virtualConsole.on("jsdomError", (err) => { if (!/Not implemented/.test(err.message)) errors.push(err); });
  win.ResizeObserver = class { observe() {} disconnect() {} };
  win.HTMLCanvasElement.prototype.getContext = () => null;

  const calls = [];
  const sessions = [];
  const topicList = topics ?? [{ topic_name: "/camera", topic_type: "sensor_msgs/msg/Image" }];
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
    if (!win.closed) win.dispatchEvent(new win.MessageEvent("message", { data, source }));
  };
  const receive = (msg) => {
    if (msg?.method !== "tools/call") return;
    const { name, arguments: args } = msg.params;
    const call = { name, args: { ...args }, id: msg.id };
    const value = (tools[name] ?? defaults[name])(call.args, sessions);
    call.answer = () => post({ jsonrpc: "2.0", id: call.id, result: toolResult(value) });
    call.fail = (message) => post({ jsonrpc: "2.0", id: call.id, error: { message } });
    calls.push(call);
    if (!hold.includes(name)) setTimeout(call.answer, 1);
  };

  // jsdom's postMessage leaves event.source null; emulate a top-window round trip.
  if (top) win.postMessage = (data) => setTimeout(() => { post(data, win); receive(data); }, 1);
  else host.postMessage = receive;

  if (config) win.__ROS2_VIEWER_CONFIG__ = config;
  setup?.(win);
  win.eval(appJs);

  const $ = (sel) => win.document.querySelector(sel);
  const button = (label) => [...win.document.querySelectorAll("button")].find((b) => b.textContent.trim() === label);
  const selects = () => win.document.querySelectorAll("select");
  const change = (sel, val) => {
    sel.value = val;
    assert.equal(sel.value, val, `no option ${val}`);
    sel.dispatchEvent(new win.Event("change", { bubbles: true }));
  };
  const callsTo = (name) => calls.filter((c) => c.name === name);
  const pageEvent = (type, persisted = false) => win.dispatchEvent(new win.PageTransitionEvent(type, { persisted }));

  const viewer = {
    win, post, sessions, hold, button, callsTo, pageEvent,
    waitCall: (name, n = 1) => waitFor(() => callsTo(name).length >= n, name),
    stopped: () => callsTo("ros2_stream_stop").map((c) => c.args.session_id),
    polled: () => callsTo("ros2_stream_next").map((c) => c.args.session_id),
    collapsed: () => $("main").className === "is-collapsed",
    topicOptions: () => [...(selects()[1]?.options ?? [])].map((o) => o.value),
    errorText: () => $(".status")?.textContent ?? "",
    selectTopic: (name) => change(selects()[1], name),
    selectView: (mode) => change(selects()[0], mode),
    click(label) {
      const b = button(label);
      assert.ok(b && !b.disabled, `button ${label} is not clickable`);
      b.click();
    },
    restore() { pageEvent("pagehide", true); pageEvent("pageshow", true); },
    async ready() {
      await waitFor(() => viewer.topicOptions().includes(topicList[0].topic_name), "topic list");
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

export async function startedViewer(t, options) {
  const viewer = await openViewer(t, options);
  await viewer.ready();
  viewer.click("Start");
  await viewer.waitCall("ros2_stream_next");
  return viewer;
}
