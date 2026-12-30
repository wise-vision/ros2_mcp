#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""Workflow-lint gate: every image build and every apt install in CI goes through
scripts/retry_on_mirror_sync.sh, so one apt mirror caught mid-sync cannot fail a build (or a release).

A build or install added later without the wrapper fails here. Also pins `Acquire::Retries` in the
Dockerfile's apt steps and that the wrapper path is the right one where a job checks the scripts
out under `ci/` (the publish jobs).
"""

import pathlib
import re

import pytest

yaml = pytest.importorskip("yaml")

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
WORKFLOWS = REPO_ROOT / ".github" / "workflows"
WRAPPER = "scripts/retry_on_mirror_sync.sh"
BUILD = re.compile(r"\bdocker\s+(buildx\s+build|build)\b")
APT_INSTALL = re.compile(r"\bapt(-get)?\s+(-\S+\s+)*install\b")


def logical_lines(script):
    """The shell lines of a `run:` script, backslash continuations joined, comment lines dropped."""
    joined = re.sub(r"\\\n\s*", " ", script)
    return [ln.strip() for ln in joined.splitlines() if ln.strip() and not ln.strip().startswith("#")]


def calls_wrapper(line, prefix=""):
    return re.match(rf"{re.escape(prefix)}{re.escape(WRAPPER)}\s", line) is not None


def checkout_prefix(job):
    """'ci/' when the job checks the repository's scripts out under ci/, else ''."""
    for step in job.get("steps", []):
        if str(step.get("uses", "")).startswith("actions/checkout") and step.get("with", {}).get("path") == "ci":
            return "ci/"
    return ""


def unwrapped(workflow, pattern):
    """(job, line) for every shell line matching `pattern` that does not start with the wrapper."""
    bad = []
    for name, job in workflow["jobs"].items():
        prefix = checkout_prefix(job)
        for step in job.get("steps", []):
            for line in logical_lines(step.get("run", "")):
                if pattern.search(line) and not calls_wrapper(line, prefix):
                    bad.append((name, line))
    return bad


def matching(workflow, pattern):
    return [
        (name, line)
        for name, job in workflow["jobs"].items()
        for step in job.get("steps", [])
        for line in logical_lines(step.get("run", ""))
        if pattern.search(line)
    ]


def load(name):
    return yaml.safe_load((WORKFLOWS / name).read_text(encoding="utf-8"))


def test_the_wrapper_exists_and_is_executable():
    assert (REPO_ROOT / WRAPPER).is_file()
    assert (REPO_ROOT / WRAPPER).stat().st_mode & 0o100


def test_every_docker_build_goes_through_the_wrapper():
    wf = load("docker_image.yml")
    builds = matching(wf, BUILD)
    assert {job for job, _ in builds} == {
        "build_image",
        "build_image_arm64",
        "build_and_push_amd64",
        "build_and_push_arm64",
    }, builds
    assert unwrapped(wf, BUILD) == []


def test_the_publish_jobs_use_the_scripts_checked_out_under_ci():
    wf = load("docker_image.yml")
    for job in ("build_and_push_amd64", "build_and_push_arm64"):
        assert checkout_prefix(wf["jobs"][job]) == "ci/"
        (line,) = [ln for j, ln in matching(wf, BUILD) if j == job]
        assert line.startswith(f"ci/{WRAPPER} docker buildx build "), line


@pytest.mark.parametrize("name", ["docker_image.yml", "server_tests.yml", "docs_gen.yml"])
def test_every_apt_install_goes_through_the_wrapper(name):
    wf = load(name)
    assert unwrapped(wf, APT_INSTALL) == []


@pytest.mark.parametrize("name", ["server_tests.yml", "docs_gen.yml"])
def test_the_apt_install_steps_exist(name):
    assert len(matching(load(name), APT_INSTALL)) == 1


def test_every_workflow_apt_install_in_the_repo_is_covered_by_this_test():
    covered = {"docker_image.yml", "server_tests.yml", "docs_gen.yml"}
    for path in sorted(WORKFLOWS.glob("*.yml")):
        if path.name in covered:
            continue
        assert not APT_INSTALL.search(path.read_text(encoding="utf-8")), f"{path.name}: add it to this test"


def test_the_dockerfile_apt_steps_retry_short_network_blips():
    text = (REPO_ROOT / "Dockerfile").read_text(encoding="utf-8")
    steps = re.findall(r"apt-get\s[^;&|]*\b(?:update|upgrade|install)\b[^;&|]*", text)
    assert len(steps) == 5, steps  # update + upgrade (Rolling) in both stages, one install
    for step in steps:
        assert "-o Acquire::Retries=3" in step, step


# ---- the checker itself: it must catch what it claims to catch --------------------------------------


def test_the_checker_flags_a_build_or_install_added_without_the_wrapper():
    wf = yaml.safe_load(
        """
jobs:
  a:
    steps:
      - run: |
          docker build -t x .
          apt-get update && apt-get install -y curl
      - run: docker buildx build --load -t y .
"""
    )
    assert [ln for _, ln in unwrapped(wf, BUILD)] == ["docker build -t x .", "docker buildx build --load -t y ."]
    assert [ln for _, ln in unwrapped(wf, APT_INSTALL)] == ["apt-get update && apt-get install -y curl"]


def test_the_checker_flags_the_wrong_path_in_a_job_that_checks_out_under_ci():
    wf = yaml.safe_load(
        """
jobs:
  a:
    steps:
      - uses: actions/checkout@v5
        with: {path: ci}
      - run: scripts/retry_on_mirror_sync.sh docker buildx build -t y src
"""
    )
    assert len(unwrapped(wf, BUILD)) == 1


def test_the_checker_accepts_a_multi_line_wrapped_build_and_ignores_comments():
    wf = yaml.safe_load(
        """
jobs:
  a:
    steps:
      - run: |
          # docker build -t not-a-command .
          scripts/retry_on_mirror_sync.sh docker buildx build --pull \\
            --load -t y src
"""
    )
    assert unwrapped(wf, BUILD) == []
