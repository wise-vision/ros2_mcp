/*
 * Copyright (C) 2025 wisevision
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

import { callTool } from "./mcp-bridge";

/** Stop a session the viewer no longer wants. Nothing is left to report a failure to. */
export function discardSession(sessionId: string): void {
  callTool("ros2_stream_stop", { session_id: sessionId }).catch(() => {});
}

/**
 * The one server session the viewer holds. Each time the viewer goes away a new generation begins: whatever
 * was begun in an earlier one and still waits for an answer is dead, also on a restored page.
 */
export function createStreamSession() {
  let id: string | null = null;
  let generation = 0;
  let away = false; // hidden or unmounted: nothing may start
  let startingIn: number | null = null; // the generation of the start in flight

  return {
    get id() {
      return id;
    },
    get generation() {
      return generation;
    },
    get starting() {
      return startingIn === generation;
    },
    /** Claim the one start: its generation, or null if none may be made now. */
    beginStart(): number | null {
      if (away || id || startingIn === generation) return null;
      startingIn = generation;
      return generation;
    },
    endStart(begunIn: number): void {
      if (startingIn === begunIn) startingIn = null;
    },
    hold(sessionId: string | null): void {
      id = sessionId;
    },
    release(): void {
      id = null;
    },
    leave(): void {
      if (id) discardSession(id);
      id = null;
      generation++;
      away = true;
    },
    comeBack(): void {
      away = false;
    },
  };
}
