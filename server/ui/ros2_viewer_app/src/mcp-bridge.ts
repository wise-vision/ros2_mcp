/*
 * Copyright (C) 2026 wisevision
 *
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

interface MCPBridge {
  callTool?: (params: { name: string; arguments: Record<string, unknown> }) => Promise<unknown>;
  tools?: { call?: (name: string, args: Record<string, unknown>) => Promise<unknown> };
}

const pending = new Map<number, { resolve: (value: unknown) => void; reject: (reason: unknown) => void }>();
let rpcId = 1;

if (typeof window !== "undefined") {
  window.addEventListener("message", (ev: MessageEvent) => {
    // No host origin is known; require parent window and reject null source if detached.
    if (!ev.source || ev.source !== window.parent) return;
    const msg = ev.data;
    if (!msg || typeof msg !== "object") return;
    if (msg.jsonrpc !== "2.0" || msg.id == null) return;
    // Ignore JSON-RPC requests (host requests, or our own when top window).
    if (msg.method !== undefined) return;
    const p = pending.get(msg.id);
    if (!p) return;
    pending.delete(msg.id);
    if (msg.error) p.reject(msg.error);
    else p.resolve(msg.result);
  });
}

const ANSWER_TIMEOUT_MS = 8000;
const NO_ANSWER = { message: "Timeout waiting for host response." };

function withTimeout(answer: Promise<unknown>): Promise<unknown> {
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => reject(NO_ANSWER), ANSWER_TIMEOUT_MS);
    answer.then(resolve, reject).finally(() => clearTimeout(timer));
  });
}

export async function callTool(name: string, finalArgs: Record<string, unknown> = {}): Promise<unknown> {
  const g = globalThis as Record<string, unknown>;
  const bridge = (g.mcp || g.MCP || g.__MCP__ || null) as MCPBridge | null;
  if (typeof bridge?.callTool === "function") {
    return await withTimeout(bridge.callTool({ name, arguments: finalArgs }));
  }
  if (typeof bridge?.tools?.call === "function") {
    return await withTimeout(bridge.tools.call(name, finalArgs));
  }
  const id = rpcId++;
  const answer = new Promise((resolve, reject) => {
    pending.set(id, { resolve, reject });
    window.parent?.postMessage({ jsonrpc: "2.0", id, method: "tools/call", params: { name, arguments: finalArgs } }, "*");
  });
  return await withTimeout(answer).finally(() => pending.delete(id));
}

export function extractFirstText(result: unknown): string | null {
  const content = (result as { content?: unknown })?.content ?? result;
  if (!Array.isArray(content)) return null;
  const t = content.find((c: { type: string; text?: string }) => c?.type === "text");
  return t?.text ?? null;
}
