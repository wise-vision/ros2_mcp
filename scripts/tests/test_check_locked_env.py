#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
"""scripts/check_locked_env.py: a distro copy must never stand in for a locked package."""

import importlib.util
import pathlib
import sys
from types import SimpleNamespace

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("check_locked_env", ROOT / "scripts" / "check_locked_env.py")
cle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cle)


def _dist(name, version, where, requires=None):
    return SimpleNamespace(metadata={"Name": name}, version=version, requires=requires,
                           locate_file=lambda _p, w=where: pathlib.Path(w))


@pytest.fixture
def env(monkeypatch):
    def setup(*dists):
        monkeypatch.setattr(cle.md, "distributions", lambda: list(dists))
        first = {}
        for d in dists:
            first.setdefault(cle._norm(d.metadata["Name"]), d)
        monkeypatch.setattr(cle.md, "distribution", lambda n: first[cle._norm(n)])
    return setup


VENV = pathlib.Path("/app/.venv")
SITE = "/app/.venv/lib/python3.12/site-packages"
SYSTEM = "/usr/lib/python3/dist-packages"
LOCK = {n: {v} for n, v in [("numpy", "1.26.4"), ("pyyaml", "6.0.3"), ("colorama", "0.4.6"),
                            ("click", "8.1.8"), ("pytest", "8.4.2"), ("typer", "0.19.2")]}


def test_locked_copies_in_the_venv_pass(env):
    # the distro copy underneath the venv's numpy is never imported
    env(_dist("numpy", "1.26.4", SITE), _dist("PyYAML", "6.0.3", SITE), _dist("numpy", "1.21.5", SYSTEM),
        _dist("rclpy", "7", "/opt/ros"))
    assert cle.check(LOCK, VENV) == []


def test_a_system_copy_of_a_required_package_is_reported_even_at_a_locked_version(env):
    env(_dist("app", "1", SITE, ["NumPy (>=1.26); python_version >= '3'"]), _dist("numpy", "1.26.4", SYSTEM))
    (problem,) = cle.check(LOCK, VENV)
    assert "numpy" in problem and "not the venv" in problem


def test_an_unlocked_version_in_the_venv_is_reported(env):
    env(_dist("PyYAML", "5.4.1", SITE))
    (problem,) = cle.check(LOCK, VENV)
    assert "pyyaml 5.4.1" in problem


def test_a_venv_copy_shadowed_by_a_copy_elsewhere_is_reported_even_if_nothing_requires_it(env):
    env(_dist("pytest", "9.9.9", "/opt/ros/rolling/lib/python3.14/site-packages"), _dist("pytest", "8.4.2", SITE))
    (problem,) = cle.check(LOCK, VENV)
    assert "pytest" in problem and "not the venv" in problem


def test_a_windows_only_dependency_shipped_by_the_distro_is_not_reported(env):
    # ROS 2 Rolling ships colorama for ros2cli, which is not in the venv and so requires nothing
    env(_dist("pytest", "8.4.2", SITE, ["colorama>=0.4; sys_platform == 'win32'"]),
        _dist("click", "8.1.8", SITE, None), _dist("colorama", "0.4.6", SYSTEM),
        _dist("ros2cli", "0.40.0", "/opt/ros/rolling/lib/python3.14/site-packages", ["colorama"]))
    assert cle.check(LOCK, VENV) == []


@pytest.mark.parametrize("marker, needed", [("", True), ("; sys_platform == 'win32'", False)])
def test_an_extra_is_followed_only_through_a_requirement_that_counts(env, marker, needed):
    env(_dist("app", "1", SITE, [f"typer[all]{marker}"]),
        _dist("typer", "0.19.2", SITE, ["colorama; extra == 'all'"]),
        _dist("colorama", "0.4.6", SYSTEM))
    assert [p.split()[0] for p in cle.check(LOCK, VENV)] == (["colorama"] if needed else [])


def test_an_unparseable_requirement_is_reported_and_warned_about_without_crashing(env, capsys):
    env(_dist("app", "1", SITE, ["numpy ((( >=", "pyyaml>=6"]), _dist("numpy", "1.26.4", SYSTEM),
        _dist("PyYAML", "6.0.3", SYSTEM))
    problems = cle.check(LOCK, VENV)
    assert sorted(p.split()[0] for p in problems) == ["numpy", "pyyaml"]  # the parseable sibling is not dropped
    warnings = [line for line in capsys.readouterr().err.splitlines() if "warning" in line]
    assert len(warnings) == 1 and "numpy ((( >=" in warnings[0]


def test_the_real_lock_is_read():
    """An empty answer would make the guard pass without checking anything."""
    locked = cle.locked_versions((ROOT / "uv.lock").read_text())
    assert {"numpy", "pillow", "mcp", "certifi"} <= set(locked)
    assert all(versions for versions in locked.values()) and len(locked["numpy"]) == 2  # one per Python range


def test_refuses_to_run_outside_a_venv(monkeypatch):
    monkeypatch.setattr(sys, "prefix", sys.base_prefix)
    assert cle.main(["x", str(ROOT / "uv.lock")]) == 2


def test_missing_packaging_fails_closed_with_exit_2(monkeypatch, tmp_path, capsys):
    lock = tmp_path / "uv.lock"
    lock.write_text("")
    monkeypatch.setattr(sys, "prefix", str(tmp_path))  # pretend to be in a venv
    monkeypatch.setattr(cle, "check", lambda *a: pytest.fail("the check ran without packaging"))
    for mod in [m for m in sys.modules if m == "packaging" or m.startswith("packaging.")]:
        monkeypatch.delitem(sys.modules, mod)
    monkeypatch.setitem(sys.modules, "packaging", None)  # `import packaging...` raises ImportError
    assert cle.main(["x", str(lock)]) == 2
    err = capsys.readouterr().err.strip().splitlines()
    assert len(err) == 1 and "packaging" in err[0]
