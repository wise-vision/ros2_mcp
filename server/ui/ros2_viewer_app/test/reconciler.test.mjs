/*
 * Copyright (C) 2025 wisevision
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

// Randomized test of src/stream-session.ts alone: a fake server with random delays, failures and errors, and random
// user events at random moments. Every sequence follows from its seed: `SEED=<n> node --test test/reconciler.test.mjs`
// replays one.

import assert from "node:assert/strict";
import { test } from "node:test";
import { fileURLToPath } from "node:url";
import { build } from "esbuild";

const bundle = await build({
  entryPoints: [fileURLToPath(new URL("../src/stream-session.ts", import.meta.url))],
  bundle: true,
  write: false,
  format: "esm",
});
const { createStreamSession } = await import(
  `data:text/javascript;base64,${Buffer.from(bundle.outputFiles[0].text).toString("base64")}`
);

const SEQUENCES = 3000;
const STREAMS = ["/a", "/b"].flatMap((topic) =>
  ["image", "plot"].map((view) => ({ topic, view, params: { topic, view } }))
);

/** mulberry32 */
function random(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), a | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Lets every promise chain run out. */
const drain = () => new Promise((resolve) => setImmediate(resolve));

async function sequence(seed, seen) {
  const rng = random(seed);
  const below = (n) => Math.floor(rng() * n);
  const chance = (p) => rng() < p;

  const queue = []; // what will happen later, in virtual time
  let now = 0;
  let order = 0;
  const later = (delay, run) => queue.push({ at: now + delay, order: order++, run });
  const step = () => {
    if (!queue.length) return;
    queue.sort((x, y) => x.at - y.at || x.order - y.order);
    const next = queue.shift();
    now = next.at;
    next.run();
  };

  // The server.
  let calm = false; // no more failures: things are left to settle
  const live = new Map(); // id -> the params it was started with
  const failedStops = new Map(); // id -> how often its stop failed
  let ids = 0;

  // What the client did and got.
  const delivered = new Map(); // id -> answered to the client
  const stopSent = new Set();
  const inFlight = new Set(); // start and stop requests the loop may be waiting for
  const leftBehind = new Set(); // ids whose stop the loop does not wait for
  const polls = [];
  const problems = [];
  let leaving = false;
  let state = { state: "stopped", wanted: null, paused: false };

  function call(tool, args) {
    const request = { tool, abandoned: false };
    return new Promise((resolve, reject) => {
      const answer = (run) => later(1 + below(8), run);
      if (tool === "ros2_stream_start") {
        inFlight.add(request);
        answer(() => {
          inFlight.delete(request);
          const fate = calm ? 1 : rng();
          if (fate < 0.08) return reject(new Error("timeout"));
          if (fate < 0.16) return resolve({ error: "no publisher" });
          const id = `s${++ids}`;
          live.set(id, args);
          delivered.set(id, args);
          if (request.abandoned) leftBehind.add(id);
          resolve({ session_id: id });
        });
      } else if (tool === "ros2_stream_stop") {
        const id = args.session_id;
        stopSent.add(id);
        if (leaving) leftBehind.add(id);
        request.abandoned = leftBehind.has(id);
        inFlight.add(request);
        answer(() => {
          inFlight.delete(request);
          if (!calm && chance(0.15)) {
            failedStops.set(id, (failedStops.get(id) ?? 0) + 1);
            seen.failedStops++;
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
      if (stopSent.has(frame.from)) problems.push(`a frame of the stopped ${frame.from} was shown`);
      if (started.topic !== wanted.topic || started.view !== wanted.view) problems.push("a frame of another stream");
    },
    onError: () => {},
    log: () => {},
  });

  const held = () => [...delivered.keys()].filter((id) => !stopSent.has(id));
  const check = () => {
    if (held().length > 1) problems.push(`two sessions held: ${held()}`);
    const waited = [...inFlight].filter((r) => !r.abandoned);
    if (waited.length > 1) problems.push(`requests overlap: ${waited.map((r) => r.tool)}`);
    // Progress: what is wanted and not there yet is being asked for, not waiting behind a left request.
    if (session.wanted && !held().length && !waited.length) problems.push("wanted, but nothing is under way");
  };

  let away = false;
  async function event(drained) {
    const pick = rng();
    if (pick < 0.45) {
      const accepted = session.want(STREAMS[below(chance(0.5) ? 2 : STREAMS.length)]);
      if (accepted === away) problems.push(`want() answered ${accepted} while away=${away}`);
    } else if (pick < 0.62) {
      session.want(null);
    } else if (pick < 0.72) {
      for (const request of inFlight) request.abandoned = true;
      if ([...inFlight].some((r) => r.tool === "ros2_stream_start")) seen.leftWithStartInFlight++;
      if ([...inFlight].some((r) => r.tool === "ros2_stream_stop")) seen.leftWithStopInFlight++;
      leaving = true;
      session.leave();
      leaving = false;
      away = true;
      // The page may die now: everything the client knows of must have been asked to stop. (An answer whose
      // promise chain is still running is the exception: no event of a browser can come in between.)
      if (!drained) await drain();
      if (held().length) problems.push(`leave() did not stop ${held()}`);
    } else if (pick < 0.86) {
      session.comeBack();
      away = false;
    } else {
      session.setPaused(chance(0.5));
    }
  }

  const events = 4 + below(30);
  let drained = true;
  for (let i = 0; i < events; i++) {
    for (let steps = below(10); steps > 0; steps--) {
      step();
      // Sometimes the next thing happens before the last answer has been worked through.
      drained = chance(0.8);
      if (drained) {
        await drain();
        check();
      } else {
        for (let ticks = below(6); ticks > 0; ticks--) await null;
      }
    }
    await event(drained);
    await drain();
    check();
    drained = true;
  }

  // Let things settle, then look.
  await drain();
  calm = true;
  const run = async (steps) => {
    for (let i = 0; i < steps; i++) {
      step();
      await drain();
      check();
    }
  };
  await run(150);
  if (state.paused) {
    seen.pausedAtEnd++;
    polls.length = 0;
    await run(30);
    if (polls.length) problems.push(`polled while paused: ${polls}`);
    session.setPaused(false);
    await drain();
  }
  polls.length = 0;
  await run(40);

  const orphaned = (id) => failedStops.get(id) >= 2; // tried twice, then dropped
  const running = [...live.keys()].filter((id) => !orphaned(id));
  seen.orphaned += live.size - running.length;
  const wanted = session.wanted;
  if (wanted) {
    seen.endedStreaming++;
    assert.equal(running.length, 1, `live sessions: ${running}`);
    assert.deepEqual(live.get(running[0]), wanted.params, "the live session is not the wanted stream");
    assert.equal(state.state, "streaming");
    assert.ok(polls.length > 0, "the live session is not polled");
    assert.deepEqual([...new Set(polls)], running, "another session is polled");
  } else {
    seen.endedStopped++;
    assert.deepEqual(running, [], "live sessions although nothing is wanted");
    assert.equal(state.state, "stopped");
    assert.deepEqual(polls, [], "polling although nothing is wanted");
  }
  assert.deepEqual([...new Set(problems)], []);
}

test(`${SEQUENCES} random sequences end with the server matching what is wanted`, async (t) => {
  const seen = {
    endedStreaming: 0,
    endedStopped: 0,
    pausedAtEnd: 0,
    failedStops: 0,
    orphaned: 0,
    leftWithStartInFlight: 0,
    leftWithStopInFlight: 0,
  };
  const one = process.env.SEED ? Number(process.env.SEED) : null;
  for (let seed = one ?? 1; seed <= (one ?? SEQUENCES); seed++) {
    try {
      await sequence(seed, seen);
    } catch (error) {
      throw new Error(`seed ${seed}: ${error.message}`, { cause: error });
    }
  }
  t.diagnostic(JSON.stringify(seen));
  // The sequences must reach the cases they are for.
  if (one === null) for (const [name, count] of Object.entries(seen)) assert.ok(count > 20, `${name}: ${count}`);
});
