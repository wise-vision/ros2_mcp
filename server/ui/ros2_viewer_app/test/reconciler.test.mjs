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
import { fileURLToPath } from "node:url";
import { build } from "esbuild";

const js = (
  await build({
    entryPoints: [fileURLToPath(new URL("../src/stream-session.ts", import.meta.url))],
    bundle: true, write: false, format: "esm",
  })
).outputFiles[0].text;
const { createStreamSession } = await import(`data:text/javascript;base64,${Buffer.from(js).toString("base64")}`);

const SEQUENCES = 3000;
const STREAMS = ["/a", "/b"].flatMap((topic) => ["image", "plot"].map((view) => ({ topic, view, params: { topic, view } })));
const drain = () => new Promise((r) => setImmediate(r));

function random(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), a | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

async function sequence(seed) {
  const rng = random(seed);
  const below = (n) => Math.floor(rng() * n);
  const chance = (p) => rng() < p;

  const queue = [];
  let now = 0, order = 0, ids = 0, calm = false, leaving = false, away = false;
  const later = (delay, run) => queue.push({ at: now + delay, order: order++, run });
  const step = () => {
    if (!queue.length) return;
    queue.sort((x, y) => x.at - y.at || x.order - y.order);
    const next = queue.shift();
    now = next.at;
    next.run();
  };

  const live = new Map(), failedStops = new Map(), delivered = new Map();
  const stopSent = new Set(), inFlight = new Set(), leftBehind = new Set();
  const polls = [], problems = [];
  let state = { state: "stopped", wanted: null, paused: false };

  function call(tool, args) {
    const req = { tool, abandoned: false };
    return new Promise((resolve, reject) => {
      const answer = (run) => later(1 + below(8), run);
      if (tool === "ros2_stream_start") {
        inFlight.add(req);
        answer(() => {
          inFlight.delete(req);
          const fate = calm ? 1 : rng();
          if (fate < 0.08) return reject(new Error("timeout"));
          if (fate < 0.16) return resolve({ error: "no publisher" });
          const id = `s${++ids}`;
          live.set(id, args);
          delivered.set(id, args);
          if (req.abandoned) leftBehind.add(id);
          resolve({ session_id: id });
        });
      } else if (tool === "ros2_stream_stop") {
        const id = args.session_id;
        stopSent.add(id);
        if (leaving) leftBehind.add(id);
        req.abandoned = leftBehind.has(id);
        inFlight.add(req);
        answer(() => {
          inFlight.delete(req);
          if (!calm && chance(0.15)) {
            failedStops.set(id, (failedStops.get(id) ?? 0) + 1);
            return chance(0.5) ? reject(new Error("timeout")) : resolve({ error: "busy" });
          }
          resolve(live.delete(id) ? { stopped: true } : { error: "Unknown session_id" });
        });
      } else {
        const id = args.session_id;
        polls.push(id);
        answer(() => {
          if (!live.has(id)) return resolve({ error: "Unknown session_id" });
          const fate = calm ? 1 : rng();
          if (fate < 0.02) return resolve({ error: "stream broke" });
          if (fate < 0.05) return reject(new Error("timeout"));
          resolve({ available: chance(0.7), seq: now, from: id });
        });
      }
    });
  }

  const session = createStreamSession({
    call,
    nextFrame: (poll) => later(1 + below(3), poll),
    onState: (next) => (state = next),
    onFrame: (frame, wanted) => {
      const started = delivered.get(frame.from);
      if (stopSent.has(frame.from)) problems.push(`frame of stopped ${frame.from}`);
      if (started.topic !== wanted.topic || started.view !== wanted.view) problems.push("frame of another stream");
    },
    onError: () => {},
  });

  const held = () => [...delivered.keys()].filter((id) => !stopSent.has(id));
  const check = () => {
    if (held().length > 1) problems.push(`two sessions held: ${held()}`);
    const waited = [...inFlight].filter((r) => !r.abandoned);
    if (waited.length > 1) problems.push(`requests overlap: ${waited.map((r) => r.tool)}`);
    if (session.wanted && !held().length && !waited.length) problems.push("wanted but idle");
  };

  let drained = true;
  for (let i = 0, events = 4 + below(30); i < events; i++) {
    for (let s = below(10); s > 0; s--) {
      step();
      drained = chance(0.8);
      if (drained) { await drain(); check(); }
      else for (let k = below(6); k > 0; k--) await null;
    }
    const pick = rng();
    if (pick < 0.45) {
      if (session.want(STREAMS[below(chance(0.5) ? 2 : STREAMS.length)]) === away) problems.push("want/away mismatch");
    } else if (pick < 0.62) {
      session.want(null);
    } else if (pick < 0.72) {
      for (const r of inFlight) r.abandoned = true;
      leaving = true; session.leave(); leaving = false; away = true;
      if (!drained) await drain();
      if (held().length) problems.push(`leave() did not stop ${held()}`);
    } else if (pick < 0.86) {
      session.comeBack(); away = false;
    } else {
      session.setPaused(chance(0.5));
    }
    await drain();
    check();
    drained = true;
  }

  await drain();
  calm = true;
  const run = async (n) => { for (let i = 0; i < n && queue.length; i++) { step(); await drain(); check(); } };
  await run(50);
  if (state.paused) {
    polls.length = 0;
    await run(15);
    if (polls.length) problems.push(`polled while paused: ${polls}`);
    session.setPaused(false);
    await drain();
  }
  polls.length = 0;
  await run(15);

  const running = [...live.keys()].filter((id) => (failedStops.get(id) ?? 0) < 2);
  if (session.wanted) {
    assert.equal(running.length, 1, `live sessions: ${running}`);
    assert.deepEqual(live.get(running[0]), session.wanted.params);
    assert.equal(state.state, "streaming");
    assert.ok(polls.length > 0);
    assert.deepEqual([...new Set(polls)], running);
  } else {
    assert.deepEqual(running, []);
    assert.equal(state.state, "stopped");
    assert.deepEqual(polls, []);
  }
  assert.deepEqual([...new Set(problems)], []);
}

test(`${SEQUENCES} random sequences match wanted stream`, async () => {
  const one = process.env.SEED ? Number(process.env.SEED) : null;
  for (let seed = one ?? 1; seed <= (one ?? SEQUENCES); seed++) {
    try { await sequence(seed); }
    catch (err) { throw new Error(`seed ${seed}: ${err.message}`, { cause: err }); }
  }
});
