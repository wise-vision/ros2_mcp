/*
 * Copyright (C) 2026 wisevision
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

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

export interface Reply {
  session_id?: string;
  error?: string;
  available?: boolean;
  seq?: number;
}

export interface StreamIO {
  call(tool: string, args: Record<string, unknown>): Promise<Reply>;
  nextFrame(poll: () => void): void;
  onState(state: StreamState): void;
  onFrame(frame: Reply, wanted: Wanted): void;
  onError(error: unknown): void;
}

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
  let request: "starting" | "stopping" | null = null;
  let abandon = () => {};
  let busy = false;
  let away = false;

  const report = () =>
    io.onState({
      state: request ?? (session ? "streaming" : "stopped"),
      wanted,
      paused: session?.paused ?? false,
    });

  function requestStop(id: string): Promise<void> {
    const attempt = () =>
      io.call("ros2_stream_stop", { session_id: id }).then((reply) => {
        if (reply.error) throw reply.error;
      });
    return attempt().catch(attempt);
  }

  const unlessLeft = (pending: Promise<unknown>) =>
    new Promise<boolean>((resolve) => {
      abandon = () => resolve(false);
      const answered = () => resolve(true);
      pending.then(answered, answered);
    });

  async function stop(id: string): Promise<void> {
    // Clear first so in-flight polls ignore late replies.
    session = null;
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
      started.then(requestStop).catch(() => {});
      return;
    }
    try {
      session = { id: await started, wanted: goal, seq: 0, paused: false, polling: false };
      if (sameStream(goal, wanted)) io.onError(null);
    } catch (error) {
      if (!sameStream(goal, wanted)) return;
      wanted = null;
      io.onError(error);
    }
  }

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

  async function poll(polled: Session): Promise<void> {
    if (polled.polling) return;
    polled.polling = true;
    while (polled === session && !polled.paused) {
      try {
        const reply = await io.call("ros2_stream_next", { session_id: polled.id, after_seq: polled.seq });
        if (polled !== session) return;
        if (reply.error) {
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
    want(next: Wanted | null): boolean {
      if (away) return false;
      if (next ? sameStream(next, wanted) : !wanted) return true;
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
    // Dispatch stop synchronously before returning; pagehide/unload may kill the page right after.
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
