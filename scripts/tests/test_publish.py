#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""scripts/publish.sh (against stub `docker` and `git`), and the two security rules of the workflows:
publish jobs never run for pull requests, and no expression is interpolated into a script."""
import os
import pathlib
import stat
import subprocess

import pytest
import yaml

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
PUBLISH = REPO_ROOT / "scripts" / "publish.sh"
WORKFLOWS = REPO_ROOT / ".github" / "workflows"
REPO = "example/ros2_mcp"

GIT_STUB = r"""#!/usr/bin/env bash
# Stub git: `ls-remote --tags <remote>` lists STUB_TAGS (annotated ones also with a peeled ^{} line).
echo "git $*" >> "$STUB_LOG"
[ -n "${STUB_GIT_FAIL:-}" ] && { echo "fatal: unable to access" >&2; exit 128; }
for t in $STUB_TAGS; do
  printf '%s\trefs/tags/%s\n' 0123456789abcdef0123456789abcdef01234567 "$t"
  printf '%s\trefs/tags/%s^{}\n' 89abcdef0123456789abcdef0123456789abcdef "$t"
done
"""

STUB = r"""#!/usr/bin/env bash
# Stub docker: imagetools inspect answers from env, everything is logged.
echo "$*" >> "$STUB_LOG"
if [ "$1 $2 $3" = "buildx imagetools inspect" ]; then
  ref=$4
  for e in $STUB_ERROR; do
    [ "$e" = "$ref" ] && { echo "${STUB_ERROR_MSG:-dial tcp: i/o timeout}" >&2; exit "${STUB_ERROR_RC:-1}"; }
  done
  for e in $STUB_EXISTING; do
    if [ "$e" = "$ref" ]; then
      if [ "${5:-}" = "--format" ]; then
        for kv in $STUB_LABELS; do [ "${kv%%=*}" = "$ref" ] && { echo "${kv#*=}"; exit 0; }; done
        echo ""; exit 0
      fi
      echo "Name: $ref"; exit 0
    fi
  done
  echo "ERROR: docker.io/$ref: not found" >&2; exit 1
fi
if [ "$1 $2 $3" = "buildx imagetools create" ] && [ -n "${STUB_CREATE_FAIL:-}" ]; then
  echo "ERROR: failed to push" >&2; exit 1
fi
exit 0
"""


@pytest.fixture
def docker(tmp_path):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    stub = bin_dir / "docker"
    stub.write_text(STUB)
    stub.chmod(stub.stat().st_mode | stat.S_IEXEC)
    git = bin_dir / "git"
    git.write_text(GIT_STUB)
    git.chmod(git.stat().st_mode | stat.S_IEXEC)
    log = tmp_path / "docker.log"
    log.write_text("")

    def run(*args, existing=(), error=(), labels=None, release="", tags=(), git_fail=False,
            run_id="", error_msg=None, error_rc=None, create_fail=False,
            remote="https://example.invalid/repo"):
        env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}", STUB_LOG=str(log),
                   STUB_EXISTING=" ".join(existing), STUB_ERROR=" ".join(error),
                   STUB_LABELS=" ".join(f"{k}={v}" for k, v in (labels or {}).items()),
                   RELEASE=release, RELEASE_REMOTE=remote or "",
                   STUB_ERROR_MSG=error_msg or "", STUB_ERROR_RC=str(error_rc or 1),
                   STUB_CREATE_FAIL="1" if create_fail else "",
                   STUB_TAGS=" ".join(tags), STUB_GIT_FAIL="1" if git_fail else "",
                   RUN_ID=run_id)
        r = subprocess.run(["bash", str(PUBLISH), *args], capture_output=True, text=True, env=env, check=False,
                           timeout=60)
        return r, log.read_text().splitlines()
    return run


# --- check-immutable ---------------------------------------------------------------------------

def test_check_immutable_passes_when_nothing_exists(docker):
    r, calls = docker("check-immutable", REPO, "jazzy-2610.1", "humble-2610.1")
    assert r.returncode == 0, r.stderr
    assert len([c for c in calls if "imagetools inspect" in c]) == 6  # tag, -amd64, -arm64 each


@pytest.mark.parametrize("existing", ["jazzy-2610.1", "jazzy-2610.1-amd64", "jazzy-2610.1-arm64"])
def test_check_immutable_refuses_any_existing_variant(docker, existing):
    r, _ = docker("check-immutable", REPO, "jazzy-2610.1", existing=[f"{REPO}:{existing}"])
    assert r.returncode == 1
    assert "immutable" in r.stderr and "Re-run failed jobs" in r.stderr


# --- push --------------------------------------------------------------------------------------

def test_push_pushes_the_tested_local_image_under_each_arch_tag(docker):
    r, calls = docker("push", REPO, "ros2_mcp", "amd64", "jazzy-2610.1", "jazzy")
    assert r.returncode == 0, r.stderr
    assert calls == [
        f"tag ros2_mcp {REPO}:jazzy-2610.1-amd64", f"push {REPO}:jazzy-2610.1-amd64",
        f"tag ros2_mcp {REPO}:jazzy-amd64", f"push {REPO}:jazzy-amd64",
    ]
    assert not any("build" in c for c in calls), "push must not rebuild"


# --- floating tags only for the release that is still the newest ------------------------------

def test_push_without_release_does_not_consult_git(docker):
    r, calls = docker("push", REPO, "img", "amd64", "jazzy-main")
    assert r.returncode == 0, r.stderr
    assert not any(c.startswith("git ") for c in calls)


def test_rerun_of_an_older_release_keeps_floating_tags(docker):
    # "Re-run failed jobs" on 2610 after 2610.1 shipped: the cached plan still lists :jazzy.
    r, calls = docker("push", REPO, "img", "arm64", "jazzy-2610", "jazzy", "latest",
                      release="2610", tags=["2610", "2610.1"])
    assert r.returncode == 0, r.stderr
    pushed = [c for c in calls if c.startswith("push ")]
    assert pushed == [f"push {REPO}:jazzy-2610-arm64"]
    assert "no longer the newest" in r.stderr


def test_merge_of_an_older_release_keeps_floating_tags(docker):
    existing, labels = _variants("jazzy-2610", "42", "42")
    existing.append(f"{REPO}:jazzy-2610")
    r, calls = docker("merge", REPO, "42", "false", "jazzy-2610", "jazzy", existing=existing,
                      labels=labels, release="2610", tags=["2610", "2610.10", "2610.2"])
    assert r.returncode == 0, r.stderr
    creates = [c for c in calls if "imagetools create" in c]
    assert creates == [f"buildx imagetools create --tag {REPO}:jazzy-2610 {REPO}:jazzy-2610-amd64 {REPO}:jazzy-2610-arm64"]


def test_rolling_only_floating_older_release_publishes_nothing(docker):
    r, calls = docker("push", REPO, "img", "amd64", "rolling", release="2610", tags=["2610", "2610.1"])
    assert r.returncode == 0, r.stderr
    assert not any(c.startswith("push ") for c in calls)


def test_newest_is_numeric_not_lexical(docker):
    # 2610.10 > 2610.9 > 2610.2: a lexical sort would call 2610.9 the newest.
    r, calls = docker("push", REPO, "img", "amd64", "jazzy-2610.10", "jazzy",
                      release="2610.10", tags=["2610.2", "2610.9", "2610.10", "v9999", "2610.rc1"])
    assert r.returncode == 0, r.stderr
    assert f"push {REPO}:jazzy-amd64" in calls and f"push {REPO}:jazzy-2610.10-amd64" in calls


def test_unreadable_tag_list_fails_closed(docker):
    r, calls = docker("push", REPO, "img", "amd64", "jazzy-2610.1", "jazzy", release="2610.1",
                      tags=["2610.1"], git_fail=True)
    assert r.returncode == 1
    assert not any(c.startswith("push ") for c in calls)


def test_rerun_keeps_an_immutable_variant_this_run_already_pushed(docker):
    ref = f"{REPO}:jazzy-2610.1-arm64"
    r, calls = docker("push", REPO, "img", "arm64", "jazzy-2610.1", "jazzy", release="2610.1",
                      tags=["2610", "2610.1"], existing=[ref], labels={ref: "42"}, run_id="42")
    assert r.returncode == 0, r.stderr
    pushed = [c for c in calls if c.startswith("push ")]
    assert pushed == [f"push {REPO}:jazzy-arm64"], "the immutable variant must not be re-pushed"


def test_push_refuses_an_immutable_variant_from_another_run(docker):
    ref = f"{REPO}:jazzy-2610.1-arm64"
    r, calls = docker("push", REPO, "img", "arm64", "jazzy-2610.1", "jazzy", release="2610.1",
                      tags=["2610.1"], existing=[ref], labels={ref: "41"}, run_id="42")
    assert r.returncode == 1 and "immutable" in r.stderr
    assert not any(c.startswith("push ") for c in calls)


def test_merge_aligns_a_superseded_floating_tag_this_run_moved(docker):
    # 2610.1 was tagged while 2610's run was between push and merge: the variants of :jazzy
    # already carry this run's label, so the multi-arch :jazzy must follow them.
    existing, labels = _variants("jazzy", "42", "42")
    e2, l2 = _variants("jazzy-2610", "42", "42")
    existing += e2 + [f"{REPO}:jazzy", f"{REPO}:jazzy-2610"]
    labels.update(l2)
    r, calls = docker("merge", REPO, "42", "false", "jazzy-2610", "jazzy", existing=existing,
                      labels=labels, release="2610", tags=["2610", "2610.1"])
    assert r.returncode == 0, r.stderr
    creates = [c for c in calls if "imagetools create" in c]
    assert len(creates) == 2 and any(f"--tag {REPO}:jazzy " in c for c in creates)


# --- "missing" only when the registry says so ------------------------------------------------

@pytest.mark.parametrize("msg,rc", [
    ("bash: docker: command not found", 127),             # docker CLI absent
    ("docker: 'buildx' is not a docker command.", 1),     # plugin absent
    ("ERROR: unexpected status: 404 page not found", 1),  # a proxy, not the registry
    ("dial tcp: i/o timeout", 1),
])
def test_check_immutable_does_not_read_tool_failures_as_free(docker, msg, rc):
    r, _ = docker("check-immutable", REPO, "jazzy-2610.1", error=[f"{REPO}:jazzy-2610.1"],
                  error_msg=msg, error_rc=rc)
    assert r.returncode == 2 and "cannot check" in r.stderr, r.stdout + r.stderr
    assert "are free" not in r.stdout


def test_registry_manifest_unknown_means_free(docker):
    refs = [f"{REPO}:jazzy-2610.1{s}" for s in ("", "-amd64", "-arm64")]
    r, _ = docker("check-immutable", REPO, "jazzy-2610.1", error=refs,
                  error_msg="ERROR: MANIFEST_UNKNOWN: manifest unknown")
    assert r.returncode == 0, r.stderr


def test_push_fails_closed_when_the_variant_cannot_be_checked(docker):
    r, calls = docker("push", REPO, "img", "arm64", "jazzy-2610.1", "jazzy", release="2610.1",
                      tags=["2610.1"], error=[f"{REPO}:jazzy-2610.1-arm64"], run_id="42")
    assert r.returncode == 2
    assert not any(c.startswith("push ") for c in calls)


def test_merge_fails_closed_when_a_label_cannot_be_read(docker):
    # Even for an experimental distro: an unreadable registry is not "this arch failed to build".
    existing, labels = _variants("rolling", "42", "42")
    r, calls = docker("merge", REPO, "42", "true", "rolling", existing=existing, labels=labels,
                      error=[f"{REPO}:rolling-arm64"])
    assert r.returncode == 2, r.stdout + r.stderr
    assert not any("imagetools create" in c for c in calls)


def test_merge_goes_red_when_create_fails(docker):
    existing, labels = _variants("jazzy-main", "42", "42")
    r, _ = docker("merge", REPO, "42", "false", "jazzy-main", existing=existing, labels=labels,
                  create_fail=True)
    assert r.returncode != 0


def test_release_without_remote_fails_before_pushing(docker):
    r, calls = docker("push", REPO, "img", "amd64", "jazzy-2610.1", "jazzy", release="2610.1",
                      tags=["2610.1"], remote=None)
    assert r.returncode == 1 and "RELEASE_REMOTE" in r.stderr
    assert not any(c.startswith("push ") for c in calls)


# --- merge -------------------------------------------------------------------------------------

def _variants(tag, run_amd, run_arm):
    refs = {f"{REPO}:{tag}-amd64": run_amd, f"{REPO}:{tag}-arm64": run_arm}
    return list(refs), refs


def test_merge_creates_multiarch_tag_from_this_runs_variants(docker):
    existing, labels = _variants("jazzy", "42", "42")
    existing.append(f"{REPO}:jazzy")  # what imagetools create produced; merge inspects it after
    r, calls = docker("merge", REPO, "42", "false", "jazzy", existing=existing, labels=labels)
    assert r.returncode == 0, r.stderr
    assert f"buildx imagetools create --tag {REPO}:jazzy {REPO}:jazzy-amd64 {REPO}:jazzy-arm64" in calls


def test_merge_refuses_a_stale_variant_for_a_supported_distro(docker):
    existing, labels = _variants("jazzy", "42", "41")  # arm64 failed this run; last week's remains
    r, calls = docker("merge", REPO, "42", "false", "jazzy", existing=existing, labels=labels)
    assert r.returncode == 1
    assert "not this run" in r.stderr
    assert not any("imagetools create" in c for c in calls)


def test_merge_skips_a_stale_variant_for_an_experimental_distro(docker):
    existing, labels = _variants("rolling", "41", "42")
    r, calls = docker("merge", REPO, "42", "true", "rolling", existing=existing, labels=labels)
    assert r.returncode == 0
    assert "::warning::" in r.stdout
    assert not any("imagetools create" in c for c in calls)


def test_merge_treats_a_missing_variant_as_stale(docker):
    r, calls = docker("merge", REPO, "42", "false", "jazzy", existing=[f"{REPO}:jazzy-amd64"],
                      labels={f"{REPO}:jazzy-amd64": "42"})
    assert r.returncode == 1
    assert not any("imagetools create" in c for c in calls)


@pytest.mark.parametrize("args", [[], ["bogus"], ["push", REPO], ["merge", REPO, "42"],
                                  ["push", REPO, "img", "riscv64", "jazzy"]])
def test_usage_errors(docker, args):
    r, _ = docker(*args)
    assert r.returncode == 1


# --- workflow security -------------------------------------------------------------------------

def _wf(name):
    return yaml.safe_load((WORKFLOWS / name).read_text())


@pytest.mark.parametrize("job", ["build_and_push_amd64", "build_and_push_arm64", "merge_manifests"])
def test_publish_jobs_never_run_for_pull_requests(job):
    # On a pull request the planner is the PR's own code, so its outputs cannot be the only gate.
    assert "github.event_name != 'pull_request'" in _wf("docker_image.yml")["jobs"][job]["if"]


@pytest.mark.parametrize("name", ["docker_image.yml", "server_tests.yml", "release.yml"])
def test_no_expression_is_interpolated_into_a_script(name):
    for job_name, job in _wf(name)["jobs"].items():
        for step in job.get("steps", []):
            assert "${{" not in step.get("run", ""), f"{name}:{job_name}:{step.get('name')} interpolates"
