#!/usr/bin/env bash
#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
# Re-run a command while an apt mirror is in the middle of a sync.
#
#   retry_on_mirror_sync.sh <command> [args...]
#
# An Ubuntu mirror that is being synced can serve an index that names packages it does not serve
# yet ("404 Not Found", "File has unexpected size", "Hash Sum mismatch"). That window lasted 5 to
# 21 minutes in CI, longer than anything apt can retry inside one build step, so the retry goes
# around the whole command (a docker build, an apt-get install step).
#
#   * The command's stdout and stderr reach ours live and unchanged. A copy is kept to look at.
#   * Exit 0 of the command: exit 0 at once.
#   * Non-zero exit: retry ONLY when the output of that attempt contains an anchored apt mirror
#     line (see SIGNATURES). Any other failure exits at once with the command's exit code, so a
#     real build error never waits (the waits below add up to 25 minutes).
#   * At most RETRY_MIRROR_ATTEMPTS attempts (default 4), waiting RETRY_MIRROR_WAIT_1 seconds
#     (default 300) before attempt 2 and RETRY_MIRROR_WAIT_2 (default 600) before attempt 3 and
#     every later one. The last attempt therefore starts about 25 minutes of waiting after the
#     first failure: the mirror window seen in CI was 5 to 21 minutes. After the last attempt the
#     exit code is that attempt's exit code.
#   * Settings that are not non-negative integers (attempts: not >= 1) are refused with exit 2
#     before the command runs. No command is exit 2 too.
#   * SIGTERM/SIGINT end the script promptly, also during a wait: the command is stopped, the
#     exit code is 128 + signal, and the temporary files are removed on every exit path.
#
# Stdout and stderr are kept apart (stdout stays on stdout). Each stream keeps its own order; two
# lines written to different streams in the same millisecond can swap places.

set -euo pipefail

SELF=retry_on_mirror_sync

die() {
  echo "$SELF: $*" >&2
  exit 2
}

if [ "$#" -lt 1 ]; then
  die "usage: retry_on_mirror_sync.sh <command> [args...]"
fi

attempts=${RETRY_MIRROR_ATTEMPTS-4}
wait_first=${RETRY_MIRROR_WAIT_1-300}
wait_second=${RETRY_MIRROR_WAIT_2-600}
for setting in RETRY_MIRROR_ATTEMPTS:"$attempts" RETRY_MIRROR_WAIT_1:"$wait_first" RETRY_MIRROR_WAIT_2:"$wait_second"; do
  if ! [[ ${setting#*:} =~ ^[0-9]{1,9}$ ]]; then
    die "${setting%%:*} must be a non-negative integer (got '${setting#*:}')"
  fi
done
attempts=$((10#$attempts))
wait_first=$((10#$wait_first))
wait_second=$((10#$wait_second))
if [ "$attempts" -lt 1 ]; then
  die "RETRY_MIRROR_ATTEMPTS must be at least 1 (got '$attempts')"
fi

# SIGNATURES (extended regular expressions, one line each, anchored at the start of the line).
# A line is what apt prints, optionally behind BuildKit's "#<step> <seconds> " progress prefix:
#   E: Failed to fetch <url>  <reason>      (apt-get install / update; "W:" for warnings)
#   <indent><reason>                        (the continuation lines apt prints under "Err:")
lead='^(#[0-9]+ +[0-9.]+ )?'
fetch='[EW]: Failed to fetch [^[:space:]]+[[:space:]]+'
reasons='(File has unexpected size \([0-9]+ != [0-9]+\)|Mirror sync in progress\?|Hash Sum mismatch)'
signatures="${lead}${fetch}404[[:space:]]+Not Found|${lead}(${fetch}|[[:space:]]+)${reasons}"

tmp=$(mktemp -d "${TMPDIR:-/tmp}/${SELF}.XXXXXX")
child=""
sleeper=""
helpers=()

stop_group() { # stop_group <pid>: TERM the job's process group, KILL it after 5 s
  local pid=$1
  [ -n "$pid" ] || return 0
  kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || return 0
  local waited=0
  while [ "$waited" -lt 50 ]; do
    kill -0 "$pid" 2>/dev/null || return 0
    sleep 0.1
    waited=$((waited + 1))
  done
  kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
}

cleanup() {
  trap - EXIT
  stop_group "$sleeper"
  stop_group "$child"
  if [ "${#helpers[@]}" -gt 0 ]; then
    kill "${helpers[@]}" 2>/dev/null || true
    wait "${helpers[@]}" 2>/dev/null || true
  fi
  rm -rf "$tmp"
}
on_signal() { # on_signal <signal number>
  trap - TERM INT
  cleanup
  exit $((128 + $1))
}
trap cleanup EXIT
trap 'on_signal 15' TERM
trap 'on_signal 2' INT

set -m # every background job gets its own process group, so a stop reaches the command's children

attempt=1
while :; do
  dir="$tmp/attempt"
  mkdir -p "$dir"
  mkfifo "$dir/out.fifo" "$dir/err.fifo"
  tee "$dir/out" <"$dir/out.fifo" &
  tee_out=$!
  tee "$dir/err" <"$dir/err.fifo" >&2 &
  tee_err=$!
  helpers=("$tee_out" "$tee_err")
  "$@" >"$dir/out.fifo" 2>"$dir/err.fifo" &
  child=$!
  rc=0
  wait "$child" || rc=$?
  child=""
  wait "$tee_out" "$tee_err" || true
  helpers=()

  if [ "$rc" -eq 0 ]; then
    exit 0
  fi
  match=$(LC_ALL=C grep -E -h -m1 -- "$signatures" "$dir/out" "$dir/err" 2>/dev/null | head -n 1 || true)
  rm -rf "$dir"
  if [ -z "$match" ]; then
    exit "$rc"
  fi
  if [ "$attempt" -ge "$attempts" ]; then
    echo "$SELF: attempt $attempt/$attempts failed (exit $rc) with an apt mirror line; giving up: ${match:0:300}" >&2
    exit "$rc"
  fi
  if [ "$attempt" -eq 1 ]; then
    pause=$wait_first
  else
    pause=$wait_second
  fi
  echo "$SELF: attempt $attempt/$attempts failed (exit $rc), the apt mirror looks mid-sync: ${match:0:300}" \
    "-- waiting $pause s before attempt $((attempt + 1))/$attempts" >&2
  sleep "$pause" &
  sleeper=$!
  wait "$sleeper" || true
  sleeper=""
  attempt=$((attempt + 1))
done
