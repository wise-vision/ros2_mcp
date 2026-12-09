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
from types import SimpleNamespace

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("check_locked_env", ROOT / "scripts" / "check_locked_env.py")
cle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cle)


def test_both_lock_parsers_agree_on_the_real_lock(monkeypatch):
    text = (ROOT / "uv.lock").read_text()
    full = cle.locked_versions(text)
    assert "numpy" in full and len(full) > 20
    import builtins

    real_import = builtins.__import__

    def no_tomllib(name, *a, **k):  # what Humble's Python 3.10 sees
        if name == "tomllib":
            raise ModuleNotFoundError(name)
        return real_import(name, *a, **k)

    monkeypatch.setattr(builtins, "__import__", no_tomllib)
    assert cle.locked_versions(text) == full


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
LOCK = {"numpy": {"1.26.4", "2.3.5"}, "pyyaml": {"6.0.3"}}


def test_locked_copies_in_the_venv_pass(env):
    env(_dist("numpy", "1.26.4", SITE), _dist("PyYAML", "6.0.3", SITE), _dist("rclpy", "7", "/opt/ros"))
    assert cle.check(LOCK, VENV) == []


def test_a_system_copy_is_reported_even_at_a_locked_version(env):
    # a venv distribution needs numpy; the distro copy is what imports get
    env(_dist("app", "1", SITE, ["numpy>=1.26"]), _dist("numpy", "1.26.4", "/usr/lib/python3/dist-packages"))
    (problem,) = cle.check(LOCK, VENV)
    assert "numpy" in problem and "not the venv" in problem


def test_an_unlocked_version_in_the_venv_is_reported(env):
    env(_dist("PyYAML", "5.4.1", SITE))
    (problem,) = cle.check(LOCK, VENV)
    assert "pyyaml 5.4.1" in problem


def test_a_shadowed_system_duplicate_is_not_reported(env):
    # venv copy first on sys.path; the distro copy underneath is never imported
    env(_dist("numpy", "1.26.4", SITE), _dist("numpy", "1.21.5", "/usr/lib/python3/dist-packages"))
    assert cle.check(LOCK, VENV) == []


def test_refuses_to_run_outside_a_venv(monkeypatch):
    import sys
    monkeypatch.setattr(sys, "prefix", sys.base_prefix)
    assert cle.main(["x", str(ROOT / "uv.lock")]) == 2


# ---------------------------------------------------------------------------
# rulings the locked contract does not cover
# ---------------------------------------------------------------------------

SYSTEM = "/usr/lib/python3/dist-packages"


def _block_packaging(monkeypatch):
    import sys

    for mod in [m for m in sys.modules if m == "packaging" or m.startswith("packaging.")]:
        monkeypatch.delitem(sys.modules, mod)
    monkeypatch.setitem(sys.modules, "packaging", None)  # `import packaging...` raises ImportError


def test_missing_packaging_fails_closed_with_exit_2(monkeypatch, tmp_path, capsys):
    import sys

    lock = tmp_path / "uv.lock"
    lock.write_text("")
    monkeypatch.setattr(sys, "prefix", str(tmp_path))  # pretend to be in a venv
    monkeypatch.setattr(cle, "check", lambda *a: pytest.fail("the check must not run (or be skipped) without packaging"))
    _block_packaging(monkeypatch)
    assert cle.main(["x", str(lock)]) == 2
    err = capsys.readouterr().err.strip().splitlines()
    assert len(err) == 1 and "packaging" in err[0]


def test_check_itself_raises_without_packaging_instead_of_passing(env, monkeypatch):
    env(_dist("app", "1", SITE, ["numpy"]), _dist("numpy", "1.26.4", SYSTEM))
    _block_packaging(monkeypatch)
    with pytest.raises(ImportError):
        cle.check(LOCK, VENV)


def test_an_unparseable_requirement_is_reported_and_warned_about_without_crashing(env, capsys):
    env(_dist("app", "1", SITE, ["numpy ((( >=", "pyyaml>=6"]), _dist("numpy", "1.26.4", SYSTEM),
        _dist("PyYAML", "6.0.3", SYSTEM))
    problems = cle.check(LOCK, VENV)
    assert sorted(p.split()[0] for p in problems) == ["numpy", "pyyaml"]  # the parseable sibling is not dropped
    warnings = [line for line in capsys.readouterr().err.splitlines() if "warning" in line]
    assert len(warnings) == 1 and "numpy ((( >=" in warnings[0]


def test_a_requirer_outside_the_venv_does_not_count(env):
    env(_dist("ros2cli", "0.40.0", "/opt/ros/rolling/lib/python3.14/site-packages", ["numpy"]),
        _dist("numpy", "1.26.4", SYSTEM))
    assert cle.check(LOCK, VENV) == []


def test_requires_none_is_a_requirer_with_nothing_to_require(env):
    env(_dist("app", "1", SITE, None), _dist("numpy", "1.26.4", SYSTEM))
    assert cle.check(LOCK, VENV) == []


def test_an_extra_is_followed_only_through_a_requirement_that_counts(env):
    # app asks typer[all] only on Windows: the extra is not asked for here, so colorama is not needed
    env(_dist("app", "1", SITE, ["typer[all]; sys_platform == 'win32'"]),
        _dist("typer", "0.19.2", SITE, ["colorama; extra == 'all'"]),
        _dist("colorama", "0.4.6", SYSTEM))
    assert cle.check({"colorama": {"0.4.6"}, "typer": {"0.19.2"}}, VENV) == []
