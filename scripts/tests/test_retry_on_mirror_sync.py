#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""scripts/retry_on_mirror_sync.sh: re-run a command only while an apt mirror is mid-sync.

Pure Python + bash: no Docker, no network, waits set to 0 (except where a test stubs `sleep` or
needs a real wait to interrupt). The mirror lines below are copied byte for byte from the CI logs
of 2026-12-09 (PRs #82 and #83).

Process hygiene: every wrapper run starts in a session of its own (`start_new_session`), and what a
test looks at or kills is "the members of THAT session" (read from /proc), never a command line
searched for host-wide. The wrapper puts the command and the wait's `sleep` in process groups of
their own, but they stay in the wrapper's session, so killing the session in `finally` reaches the
wrapper's group, the command's group and anything they started, whether the test passed or failed.
A stray `sleep` of another run, or of another suite running at the same time, is never seen.
"""

import contextlib
import os
import pathlib
import signal
import stat
import subprocess
import time

import pytest

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPT = REPO_ROOT / "scripts" / "retry_on_mirror_sync.sh"

CUPS = (
    "E: Failed to fetch http://security.ubuntu.com/ubuntu/pool/main/c/cups/"
    "libcups2_2.4.1op1-1ubuntu4.23_amd64.deb  404  Not Found [IP: 91.189.91.81 80]"
)
DBUS = (
    "E: Failed to fetch http://security.ubuntu.com/ubuntu/pool/main/d/dbus/"
    "libdbus-1-3_1.12.20-2ubuntu4.3_amd64.deb  404  Not Found [IP: 91.189.92.23 80]"
)
UNABLE = "E: Unable to fetch some archives, maybe run apt-get update or try with --fix-missing?"
SIZE = (
    "E: Failed to fetch http://archive.ubuntu.com/ubuntu/dists/jammy-updates/main/binary-amd64/Packages.xz  "
    "File has unexpected size (1354064 != 1354528). Mirror sync in progress? [IP: 91.189.91.82 80]"
)
SIZE_ONLY = "  File has unexpected size (1354064 != 1354528)"
SYNC_ONLY = "  Mirror sync in progress? [IP: 91.189.91.82 80]"
HASH = (
    "E: Failed to fetch http://archive.ubuntu.com/ubuntu/dists/jammy-updates/InRelease  Hash Sum mismatch"
)

def _session_members(sid):
    """Pids of the live (not zombie) processes whose session id is `sid`."""
    found = []
    for entry in pathlib.Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat_line = (entry / "stat").read_text()
        except OSError:
            continue
        state, _ppid, _pgrp, session = stat_line.rsplit(")", 1)[1].split()[:4]
        if int(session) == sid and state != "Z":
            found.append(int(entry.name))
    return found


def _argv(pid):
    try:
        return (pathlib.Path("/proc") / str(pid) / "cmdline").read_bytes().split(b"\0")
    except OSError:
        return []


def _kill_session(sid):
    """SIGKILL everything left in the session (wrapper group, command group, their children)."""
    for _ in range(50):
        members = _session_members(sid)
        if not members:
            return
        for pid in members:
            with contextlib.suppress(ProcessLookupError):
                os.kill(pid, signal.SIGKILL)
        time.sleep(0.02)


@contextlib.contextmanager
def started(argv, env, **popen_kwargs):
    """Popen in a session of its own; on the way out, whatever the test did, the session is killed.

    SIGINT is set back to its default in the child. A test suite started in the background by a
    non-interactive shell (`pytest ... &`) inherits SIGINT as ignored, and a shell script cannot trap a
    signal that was ignored when it started: the SIGINT test would then fail for a reason that is not
    the wrapper's.
    """
    p = subprocess.Popen(
        argv,
        env=env,
        start_new_session=True,
        text=True,
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL),
        **popen_kwargs,
    )
    try:
        yield p
    finally:
        _kill_session(p.pid)
        with contextlib.suppress(Exception):
            p.communicate(timeout=5)


def run(argv, env, timeout=30, merge_stderr=False):
    """subprocess.run, but in a session of its own that is killed afterwards, also on a timeout."""
    stderr = subprocess.STDOUT if merge_stderr else subprocess.PIPE
    with started(argv, env, stdout=subprocess.PIPE, stderr=stderr) as p:
        out, err = p.communicate(timeout=timeout)
        return subprocess.CompletedProcess(argv, p.returncode, out, err)


FAKE = r"""#!/usr/bin/env bash
# Fake command. Run N prints run N's files from $PLAN (the last run's files are reused afterwards).
calls="$PLAN/calls"
echo "$*" >> "$calls"
n=$(wc -l < "$calls")
while [ "$n" -gt 0 ] && [ ! -e "$PLAN/$n.rc" ]; do n=$((n - 1)); done
[ -e "$PLAN/$n.out" ] && cat "$PLAN/$n.out"
[ -e "$PLAN/$n.err" ] && cat "$PLAN/$n.err" >&2
exit "$(cat "$PLAN/$n.rc")"
"""


class Plan:
    """What the fake command does on run 1, 2, ...: (stdout, stderr, exit code)."""

    def __init__(self, root):
        self.dir = root / "plan"
        self.dir.mkdir()
        (self.dir / "calls").write_text("")
        self.fake = root / "fake-command"
        self.fake.write_text(FAKE)
        self.fake.chmod(0o755)
        self.tmp = root / "tmp"
        self.tmp.mkdir()
        self.n = 0

    def run(self, out="", err="", rc=0):
        self.n += 1
        (self.dir / f"{self.n}.out").write_text(out)
        (self.dir / f"{self.n}.err").write_text(err)
        (self.dir / f"{self.n}.rc").write_text(str(rc))
        return self

    @property
    def runs(self):
        return len((self.dir / "calls").read_text().splitlines())

    def env(self, **extra):
        env = dict(os.environ, PLAN=str(self.dir), TMPDIR=str(self.tmp))
        env.update({"RETRY_MIRROR_WAIT_1": "0", "RETRY_MIRROR_WAIT_2": "0"})
        env.update(extra)
        return env

    def call(self, *args, timeout=30, **env):
        return run(["bash", str(SCRIPT), str(self.fake), *args], self.env(**env), timeout=timeout)


@pytest.fixture
def plan(tmp_path):
    return Plan(tmp_path)


def wait_lines(result):
    return [ln for ln in result.stderr.splitlines() if "waiting" in ln]


def test_the_script_is_executable_bash_with_the_licence_header():
    text = SCRIPT.read_text()
    assert text.startswith("#!/usr/bin/env bash\n")
    assert "SPDX-License-Identifier: MPL-2.0" in text
    assert SCRIPT.stat().st_mode & stat.S_IXUSR


def test_success_first_time_runs_once_and_exits_0(plan):
    plan.run(out="built\n")
    r = plan.call()
    assert (r.returncode, r.stdout, plan.runs) == (0, "built\n", 1)
    assert wait_lines(r) == []


def test_mirror_failure_twice_then_success_runs_three_times(plan):
    plan.run(err=CUPS + "\n" + UNABLE + "\n", rc=100).run(err=DBUS + "\n", rc=100).run(out="ok\n")
    r = plan.call("--flag", "value with space")
    assert (r.returncode, plan.runs) == (0, 3)
    assert (plan.dir / "calls").read_text().splitlines() == ["--flag value with space"] * 3
    waits = wait_lines(r)
    assert len(waits) == 2
    assert "attempt 1/4 failed" in waits[0] and CUPS in waits[0]
    assert "attempt 2/4 failed" in waits[1] and DBUS in waits[1]


def test_mirror_failure_every_time_stops_after_four_runs_with_the_last_exit_code(plan):
    for rc in (100, 101, 102, 103):
        plan.run(err=CUPS + "\n", rc=rc)
    r = plan.call()
    assert (r.returncode, plan.runs) == (103, 4)
    assert len(wait_lines(r)) == 3
    assert "giving up" in r.stderr


def test_a_non_mirror_failure_exits_at_once_with_its_own_code(plan):
    plan.run(err="error: undefined reference to `main'\n", rc=7)
    r = plan.call(RETRY_MIRROR_WAIT_1="999")
    assert (r.returncode, plan.runs) == (7, 1)
    assert wait_lines(r) == []


def test_only_the_output_of_the_attempt_that_just_failed_counts(plan):
    plan.run(err=CUPS + "\n", rc=100).run(err="real error\n", rc=9)
    r = plan.call()
    assert (r.returncode, plan.runs) == (9, 2)


@pytest.mark.parametrize(
    "line",
    [
        CUPS,
        DBUS,
        SIZE,
        HASH,
        SIZE_ONLY,
        SYNC_ONLY,
        "#9 15.23 " + CUPS,  # BuildKit's plain progress prefix
        "W: Failed to fetch http://archive.ubuntu.com/ubuntu/dists/jammy/InRelease  Hash Sum mismatch",
    ],
    ids=["404-cups", "404-dbus", "size+sync", "hash", "size-only", "sync-only", "buildkit-prefix", "warning-form"],
)
@pytest.mark.parametrize("stream", ["out", "err"])
def test_every_signature_triggers_a_retry(plan, line, stream):
    plan.run(rc=100, **{stream: "noise\n" + line + "\nmore noise\n"}).run(out="ok\n")
    r = plan.call()
    assert (r.returncode, plan.runs) == (0, 2)
    (wait,) = wait_lines(r)
    assert line.strip() in wait


@pytest.mark.parametrize(
    "line",
    [
        "tests/test_http.py::test_missing_page - assert 404 Not Found",
        "GET /nothing 404  Not Found",
        "Failed to fetch http://example.org/x  404  Not Found",  # no apt "E: " prefix
        "E: Failed to fetch http://example.org/x  500  Internal Server Error",
        "the assertion 'Hash Sum mismatch' was expected",
        "docs: the message 'File has unexpected size' means the mirror is mid-sync",
        "Mirror sync in progress? is what apt asks",
        UNABLE,
    ],
    ids=["pytest-404", "plain-404", "no-prefix", "500", "hash-in-prose", "size-in-prose", "sync-in-prose", "unable-alone"],
)
def test_look_alikes_do_not_retry(plan, line):
    plan.run(out=line + "\n", err=line + "\n", rc=1)
    r = plan.call()
    assert (r.returncode, plan.runs) == (1, 1)
    assert wait_lines(r) == []


def test_output_passes_through_unchanged_and_in_order(tmp_path):
    cmd = tmp_path / "chatty"
    cmd.write_text(
        "#!/usr/bin/env bash\n"
        "for i in 1 2 3; do echo \"out $i\"; sleep 0.1; echo \"err $i\" >&2; sleep 0.1; done\n"
        "printf 'no newline at the end'\n"
    )
    cmd.chmod(0o755)
    env = dict(os.environ, TMPDIR=str(tmp_path))
    r = run(["bash", str(SCRIPT), str(cmd)], env)
    assert r.returncode == 0
    assert r.stdout == "out 1\nout 2\nout 3\nno newline at the end"
    assert r.stderr == "err 1\nerr 2\nerr 3\n"
    merged = run(["bash", str(SCRIPT), str(cmd)], env, merge_stderr=True)
    assert merged.stdout == "out 1\nerr 1\nout 2\nerr 2\nout 3\nerr 3\nno newline at the end"


def test_output_is_live_not_held_back_until_the_command_ends(tmp_path):
    cmd = tmp_path / "slow"
    cmd.write_text("#!/usr/bin/env bash\necho first\nsleep 3\necho last\n")
    cmd.chmod(0o755)
    with started(["bash", str(SCRIPT), str(cmd)], dict(os.environ, TMPDIR=str(tmp_path)), stdout=subprocess.PIPE) as p:
        t0 = time.monotonic()
        assert p.stdout.readline() == "first\n"
        assert time.monotonic() - t0 < 2.0
        p.communicate(timeout=30)


def test_the_commands_arguments_and_exit_code_reach_through(plan):
    plan.run(rc=3)
    r = plan.call("a", "", "--x=$HOME", "*")
    assert r.returncode == 3
    assert (plan.dir / "calls").read_text() == "a  --x=$HOME *\n"


def test_a_missing_command_exits_127_without_retrying(tmp_path):
    r = run(["bash", str(SCRIPT), str(tmp_path / "no-such-command")], dict(os.environ, TMPDIR=str(tmp_path)))
    assert r.returncode == 127
    assert "waiting" not in r.stderr


@pytest.mark.parametrize(
    "env",
    [
        {"RETRY_MIRROR_ATTEMPTS": "0"},
        {"RETRY_MIRROR_ATTEMPTS": "-1"},
        {"RETRY_MIRROR_ATTEMPTS": "two"},
        {"RETRY_MIRROR_ATTEMPTS": ""},
        {"RETRY_MIRROR_ATTEMPTS": "1.5"},
        {"RETRY_MIRROR_WAIT_1": "-5"},
        {"RETRY_MIRROR_WAIT_1": "soon"},
        {"RETRY_MIRROR_WAIT_2": "1 2"},
        {"RETRY_MIRROR_WAIT_2": ""},
    ],
)
def test_invalid_settings_are_refused_with_exit_2_before_anything_runs(plan, env):
    plan.run(rc=0)
    r = plan.call(**env)
    assert r.returncode == 2
    assert plan.runs == 0
    assert r.stdout == "" and "retry_on_mirror_sync" in r.stderr


def test_no_command_is_a_usage_error(plan):
    r = run(["bash", str(SCRIPT)], plan.env())
    assert r.returncode == 2 and "usage" in r.stderr.lower()


def test_attempts_can_be_overridden(plan):
    plan.run(err=CUPS + "\n", rc=100)
    r = plan.call(RETRY_MIRROR_ATTEMPTS="1")
    assert (r.returncode, plan.runs) == (100, 1)
    assert wait_lines(r) == []
    r = plan.call(RETRY_MIRROR_ATTEMPTS="2")
    assert (r.returncode, plan.runs) == (100, 3)  # 1 from before + 2 now


def test_default_is_four_attempts_with_waits_of_300_600_600_seconds(plan, tmp_path):
    bindir = tmp_path / "bin"
    bindir.mkdir()
    (bindir / "sleep").write_text('#!/usr/bin/env bash\necho "$*" >> "$SLEEP_LOG"\n')
    (bindir / "sleep").chmod(0o755)
    plan.run(err=CUPS + "\n", rc=100)
    env = plan.env(PATH=f"{bindir}:{os.environ['PATH']}", SLEEP_LOG=str(tmp_path / "sleep.log"))
    del env["RETRY_MIRROR_WAIT_1"], env["RETRY_MIRROR_WAIT_2"]
    r = run(["bash", str(SCRIPT), str(plan.fake)], env)
    assert (r.returncode, plan.runs) == (100, 4)
    assert (tmp_path / "sleep.log").read_text().split() == ["300", "600", "600"]
    waits = wait_lines(r)
    assert len(waits) == 3
    assert "waiting 300 s before attempt 2/4" in waits[0]
    assert "waiting 600 s before attempt 3/4" in waits[1]
    assert "waiting 600 s before attempt 4/4" in waits[2]


def _sleepers(sid, seconds):
    """Members of session `sid` that are a `sleep <seconds>` (this run's, never another run's)."""
    return [pid for pid in _session_members(sid) if _argv(pid)[:2] == [b"sleep", str(seconds).encode()]]


def _wait_for(predicate, timeout=10):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.05)
    return False


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGINT])
def test_a_signal_during_a_wait_ends_it_promptly_and_leaves_nothing_behind(plan, sig):
    plan.run(err=CUPS + "\n", rc=100)
    # SIGINT is sent to the wrapper's pid; the session keeps it away from pytest
    with started(
        ["bash", str(SCRIPT), str(plan.fake)],
        plan.env(RETRY_MIRROR_WAIT_1="4242"),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    ) as p:
        assert _wait_for(lambda: _sleepers(p.pid, 4242)), "the wait never started"
        t0 = time.monotonic()
        os.kill(p.pid, sig)
        rc = p.wait(timeout=5)
        assert time.monotonic() - t0 < 2.0
        assert rc == 128 + sig
        assert _wait_for(lambda: _session_members(p.pid) == [], timeout=2), "left behind: " + repr(
            [_argv(pid) for pid in _session_members(p.pid)]
        )
        assert list(plan.tmp.iterdir()) == []
        assert plan.runs == 1


def test_a_signal_while_the_command_runs_stops_the_command_too(tmp_path):
    cmd = tmp_path / "long"
    cmd.write_text(
        f'#!/usr/bin/env bash\necho $$ > "{tmp_path}/pid"\nsleep 5151 &\necho $! > "{tmp_path}/sleep-pid"\nwait\n'
    )
    cmd.chmod(0o755)
    tmp = tmp_path / "tmp"
    tmp.mkdir()
    with started(
        ["bash", str(SCRIPT), str(cmd)], dict(os.environ, TMPDIR=str(tmp)), stdout=subprocess.PIPE, stderr=subprocess.PIPE
    ) as p:
        assert _wait_for(lambda: _sleepers(p.pid, 5151))
        command, sleeper = (int((tmp_path / name).read_text()) for name in ("pid", "sleep-pid"))
        assert {command, sleeper} <= set(_session_members(p.pid))  # both are alive and are ours
        t0 = time.monotonic()
        p.send_signal(signal.SIGTERM)
        assert p.wait(timeout=5) == 143
        assert time.monotonic() - t0 < 2.0
        assert _wait_for(lambda: _session_members(p.pid) == [], timeout=3), "left behind: " + repr(
            [_argv(pid) for pid in _session_members(p.pid)]
        )
        assert list(tmp.iterdir()) == []


@pytest.mark.parametrize("rc,line", [(0, ""), (5, "plain failure"), (100, CUPS)])
def test_temporary_files_are_removed_on_every_exit_path(plan, rc, line):
    plan.run(err=line + "\n", rc=rc)
    plan.call(RETRY_MIRROR_ATTEMPTS="2")
    assert list(plan.tmp.iterdir()) == []
