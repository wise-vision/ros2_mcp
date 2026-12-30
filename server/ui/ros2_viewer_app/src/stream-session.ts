/*
 * Copyright (C) 2025 wisevision
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

// The life of the viewer's stream session. The viewer only says what it wants; one loop makes the server match,
// one request at a time, so that starts and stops never overlap.

/** The stream the user wants: `params` go to `ros2_stream_start`. */
export interface Wanted {
  topic: string;
  view: "image" | "pointcloud" | "plot";
  params: Record<string, unknown>;
}

export interface StreamState {
  state: "stopped" | "starting" | "streaming" | "stopping";
  wanted: Wanted | null;
  paused: boolean;
}

/** The parsed answer of a stream tool. */
export interface Reply {
  session_id?: string;
  error?: string;
  available?: boolean;
  seq?: number;
}

export interface StreamIO {
  /** Call a tool. The request has been sent when this returns; it rejects if no answer comes. */
  call(tool: string, args: Record<string, unknown>): Promise<Reply>;
  nextFrame(poll: () => void): void;
  onState(state: StreamState): void;
  onFrame(frame: Reply, wanted: Wanted): void;
  /** An error to show, or null when a new stream makes the last one obsolete. */
  onError(error: unknown): void;
  log(line: string): void;
}

/** A session the server holds and has not been asked to stop. */
interface Session {
  id: string;
  wanted: Wanted;
  seq: number;
  paused: boolean;
  polling: boolean;
}

const sameStream = (a: Wanted, b: Wanted | null) => a.topic === b?.topic && a.view === b.view;

export function createStreamSession(io: StreamIO) {
  let wanted: Wanted | null = null;
  let session: Session | null = null;
  let request: "starting" | "stopping" | null = null; // what the loop is waiting for
  let abandon = () => {}; // releases the loop from that request
  let busy = false;
  let away = false; // hidden or unmounted: nothing may start

  const report = () =>
    io.onState({
      state: request ?? (session ? "streaming" : "stopped"),
      wanted,
      paused: session?.paused ?? false,
    });

  /** Ask the server to stop a session, a second time if the first does not succeed. */
  function requestStop(id: string): Promise<void> {
    const attempt = () =>
      io.call("ros2_stream_stop", { session_id: id }).then((reply) => {
        if (reply.error) throw reply.error;
      });
    return attempt().catch(attempt);
  }

  /** Wait for a request. False if the page is left first: then its answer is no longer the loop's business. */
  const unlessLeft = (pending: Promise<unknown>) =>
    new Promise<boolean>((resolve) => {
      abandon = () => resolve(false);
      const answered = () => resolve(true);
      pending.then(answered, answered);
    });

  async function stop(id: string): Promise<void> {
    session = null; // from here on, what it still answers is ignored
    request = "stopping";
    const stopped = requestStop(id);
    report();
    if (await unlessLeft(stopped)) await stopped.catch(io.onError);
  }

  async function start(goal: Wanted): Promise<void> {
    request = "starting";
    const started = io.call("ros2_stream_start", goal.params).then((reply) => {
      if (reply.error || !reply.session_id) throw reply.error ?? "No session_id in the reply.";
      return reply.session_id;
    });
    report();
    if (!(await unlessLeft(started))) {
      started.then(requestStop).catch(() => {}); // nobody's session: stop it when it answers
      return;
    }
    try {
      session = { id: await started, wanted: goal, seq: 0, paused: false, polling: false };
      io.log(`Streaming session: ${session.id}`);
      if (sameStream(goal, wanted)) io.onError(null);
    } catch (error) {
      io.log(`Stream start failed: ${error instanceof Error ? error.message : JSON.stringify(error)}`);
      if (!sameStream(goal, wanted)) return; // no longer wanted: nothing to tell
      wanted = null;
      io.onError(error);
    }
  }

  /** The only place that starts and stops. After every answer it looks again at what is wanted now. */
  async function reconcile(): Promise<void> {
    busy = true;
    while (session ? !sameStream(session.wanted, wanted) : wanted) {
      if (session) await stop(session.id);
      else await start(wanted!);
    }
    request = null;
    busy = false;
    if (session) poll(session);
    report();
  }

  function kick(): void {
    if (busy) report();
    else reconcile();
  }

  /** At most one poll loop per session; it ends with the session, or on pause. */
  async function poll(polled: Session): Promise<void> {
    if (polled.polling) return;
    polled.polling = true;
    while (polled === session && !polled.paused) {
      try {
        const reply = await io.call("ros2_stream_next", { session_id: polled.id, after_seq: polled.seq });
        if (polled !== session) return;
        if (reply.error) {
          io.log(`Stream error: ${reply.error}`);
          io.onError(reply.error);
          wanted = null;
          kick();
          return;
        }
        if (reply.available && !polled.paused) {
          polled.seq = reply.seq || polled.seq;
          io.onFrame(reply, polled.wanted);
        }
      } catch (error) {
        if (polled !== session) return;
        io.log("Polling failed.");
        io.onError(error);
      }
      await new Promise<void>((resolve) => io.nextFrame(resolve));
    }
    polled.polling = false;
  }

  return {
    get wanted() {
      return wanted;
    },
    /** Say what is wanted now. False if the page has been left: nothing may start then. */
    want(next: Wanted | null): boolean {
      if (away) return false;
      if (next ? sameStream(next, wanted) : !wanted) return true; // nothing changes
      wanted = next;
      kick();
      return true;
    },
    setPaused(paused: boolean): void {
      if (!session) return;
      session.paused = paused;
      if (!paused) poll(session);
      report();
    },
    /** The viewer goes away: the stop is sent before this returns, as the page may die right after. */
    leave(): void {
      away = true;
      wanted = null;
      abandon();
      if (session) requestStop(session.id).catch(() => {});
      session = null;
      request = null;
      report();
    },
    comeBack(): void {
      away = false;
    },
  };
}
