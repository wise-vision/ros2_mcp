#!/usr/bin/env python3
#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""The locked-environment guard must not report a package this environment does not need.

Measured defect (every Rolling job red, 2026-12): `uv.lock` lists `colorama` because click, pytest
and typer need it on Windows (`sys_platform == 'win32'`). On Linux uv installs no colorama into the
venv. Rolling's base image ships `python3-colorama` (a dependency of `ros-rolling-ros2cli`), so the
guard saw a locked name resolving from `/usr/lib/python3/dist-packages` and failed the job, although
nothing in the venv uses it. With the guard set aside, the whole suite passes on Rolling.

The rule these tests pin down. A locked package that resolves from OUTSIDE the venv is a problem
only when this environment needs it:

- a distribution installed in the venv requires it, and the requirement's marker holds for this
  interpreter and platform, with the extras that the venv's distributions ask of each other;
- or the venv has its own copy and a copy elsewhere is imported first (shadowing).

So a distro copy standing in for a package the venv needs is still reported (the tests below that
pass before and after the change), and a package that only other platforms, other Python versions
or unrequested extras need is not.

Fake distributions carry `requires`, like `importlib.metadata.Distribution.requires`: a list of
PEP 508 requirement strings, or None.
"""

import importlib.util
import pathlib
import sys
from types import SimpleNamespace

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("check_locked_env", ROOT / "scripts" / "check_locked_env.py")
cle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cle)

VENV = pathlib.Path("/app/.venv")
SITE = "/app/.venv/lib/python3.12/site-packages"
SYSTEM = "/usr/lib/python3/dist-packages"
LOCK = {
    "numpy": {"1.26.4", "2.3.5"},
    "colorama": {"0.4.6"},
    "click": {"8.1.8"},
    "pytest": {"8.4.2"},
    "typer": {"0.19.2"},
    "rich": {"14.1.0"},
    "exceptiongroup": {"1.3.0"},
}

pytestmark = pytest.mark.skipif(sys.platform == "win32", reason="the markers below are written for a non-Windows host")


def _dist(name, version, where, requires=None):
    return SimpleNamespace(
        metadata={"Name": name}, version=version, requires=requires, locate_file=lambda _p, w=where: pathlib.Path(w)
    )


@pytest.fixture
def env(monkeypatch):
    """Install fake distributions. As on sys.path, the FIRST one listed under a name is the one imports get."""

    def setup(*dists):
        monkeypatch.setattr(cle.md, "distributions", lambda: list(dists))
        first = {}
        for d in dists:
            first.setdefault(cle._norm(d.metadata["Name"]), d)
        monkeypatch.setattr(cle.md, "distribution", lambda n: first[cle._norm(n)])

    return setup


# ---------------------------------------------------------------------------
# not needed here: must NOT be reported (these fail on the old guard)
# ---------------------------------------------------------------------------


def test_the_rolling_case_a_windows_only_dependency_shipped_by_the_distro(env):
    env(
        _dist("click", "8.1.8", SITE, ["colorama; platform_system == 'Windows'"]),
        _dist("pytest", "8.4.2", SITE, ["colorama>=0.4; sys_platform == 'win32'", "pygments>=2.7.2"]),
        _dist("typer", "0.19.2", SITE, ["click>=8.0.0", "colorama; sys_platform == 'win32'", "rich>=10.11.0"]),
        _dist("rich", "14.1.0", SITE, []),
        _dist("colorama", "0.4.6", SYSTEM),
        _dist("ros2cli", "0.40.0", "/opt/ros/rolling/lib/python3.14/site-packages", ["colorama"]),
    )
    assert cle.check(LOCK, VENV) == []


def test_a_locked_name_that_nothing_in_the_venv_requires_is_not_reported(env):
    env(_dist("click", "8.1.8", SITE, None), _dist("colorama", "0.4.6", SYSTEM))
    assert cle.check(LOCK, VENV) == []


def test_a_requirement_for_another_python_version_is_not_reported(env):
    env(
        _dist("pytest", "8.4.2", SITE, ["exceptiongroup>=1; python_version < '3'"]),
        _dist("exceptiongroup", "1.3.0", SYSTEM),
    )
    assert cle.check(LOCK, VENV) == []


def test_an_extra_that_nobody_asked_for_is_not_reported(env):
    env(
        _dist("typer", "0.19.2", SITE, ["click>=8.0.0", "colorama; extra == 'all'"]),
        _dist("click", "8.1.8", SITE, []),
        _dist("colorama", "0.4.6", SYSTEM),
    )
    assert cle.check(LOCK, VENV) == []


# ---------------------------------------------------------------------------
# needed here: MUST be reported (these pass on the old guard and must keep passing)
# ---------------------------------------------------------------------------


def test_a_distro_copy_standing_in_for_a_required_package_is_reported(env):
    env(
        _dist("mcp-server-ros-2", "2612", SITE, ["numpy>=1.26", "click"]),
        _dist("click", "8.1.8", SITE, []),
        _dist("numpy", "1.26.4", SYSTEM),
    )
    (problem,) = cle.check(LOCK, VENV)
    assert "numpy" in problem and "not the venv" in problem


def test_a_requirement_whose_marker_holds_here_is_reported(env):
    env(
        _dist("pytest", "8.4.2", SITE, ["exceptiongroup>=1; python_version >= '3'"]),
        _dist("exceptiongroup", "1.3.0", SYSTEM),
    )
    (problem,) = cle.check(LOCK, VENV)
    assert "exceptiongroup" in problem and "not the venv" in problem


def test_an_extra_that_a_venv_distribution_asked_for_is_reported(env):
    env(
        _dist("mcp-server-ros-2", "2612", SITE, ["typer[all]>=0.12"]),
        _dist("typer", "0.19.2", SITE, ["click>=8.0.0", "colorama; extra == 'all'"]),
        _dist("click", "8.1.8", SITE, []),
        _dist("colorama", "0.4.6", SYSTEM),
    )
    (problem,) = cle.check(LOCK, VENV)
    assert "colorama" in problem and "not the venv" in problem


def test_names_are_matched_however_they_are_spelled(env):
    env(_dist("Some_App", "1", SITE, ["NumPy (>=1.26)"]), _dist("numpy", "1.26.4", SYSTEM))
    (problem,) = cle.check(LOCK, VENV)
    assert "numpy" in problem


def test_a_venv_copy_shadowed_by_a_copy_elsewhere_is_reported_even_if_nothing_requires_it(env):
    # e.g. a development-group package: the project needs it, but no installed metadata says so
    env(_dist("pytest", "9.9.9", "/opt/ros/rolling/lib/python3.14/site-packages"), _dist("pytest", "8.4.2", SITE))
    (problem,) = cle.check(LOCK, VENV)
    assert "pytest" in problem and "not the venv" in problem


def test_an_unlocked_version_in_the_venv_is_still_reported(env):
    env(_dist("click", "7.0", SITE, []))
    (problem,) = cle.check(LOCK, VENV)
    assert "click 7.0" in problem
