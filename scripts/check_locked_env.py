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
"""Fail if a locked dependency this environment needs is not the copy uv.lock pins.

The venv uses --system-site-packages (rclpy comes from the distro), so a distro copy of numpy,
PyYAML, ... can be imported instead of the locked one. A copy outside the venv counts only if a
venv distribution requires it (markers and asked-for extras applied) or the venv has its own copy
that it shadows: uv.lock also lists packages for other platforms (colorama), which a distro may ship.
Known limit: an extra asked for only on the `uv` command line is invisible in installed metadata.

`packaging` is not a project dependency; without it the guard exits 2 instead of skipping.
Usage (inside the venv): python scripts/check_locked_env.py [path/to/uv.lock]
"""

from __future__ import annotations

import importlib.metadata as md
import pathlib
import re
import sys


def _norm(name: str) -> str:
    return re.sub(r"[-_.]+", "-", name).lower()


def locked_versions(lock_text: str) -> dict[str, set[str]]:
    """{normalized name: {versions}} for every registry package in a uv.lock."""
    try:
        import tomllib
    except ModuleNotFoundError:  # Python 3.10 (Humble): a project dependency there
        import tomli as tomllib
    out: dict[str, set[str]] = {}
    for pkg in tomllib.loads(lock_text).get("package", []):
        if "registry" in pkg.get("source", {}):
            out.setdefault(_norm(pkg["name"]), set()).add(pkg["version"])
    return out


_NAME = re.compile(r"\s*([A-Za-z0-9](?:[A-Za-z0-9._-]*[A-Za-z0-9])?)")


def _load_requirement():
    """`packaging.requirements.Requirement`; raises ImportError when `packaging` is not importable."""
    from packaging.requirements import Requirement

    return Requirement


def _in_venv(where: pathlib.Path, venv: pathlib.Path) -> bool:
    return where == venv or venv in where.parents


def _needed_names(venv_dists: list, requirement_cls) -> set[str]:
    """Normalized names that distributions in the venv require here (markers and asked-for extras applied)."""
    by_name: dict[str, list] = {}
    for dist in venv_dists:
        by_name.setdefault(_norm(dist.metadata["Name"] or ""), []).append(dist)
    needed: set[str] = set()
    warned: set[str] = set()

    def warn(raw: str, why: str) -> None:
        if raw not in warned:
            warned.add(raw)
            print(f"check_locked_env: warning: treating requirement {raw!r} as required ({why})", file=sys.stderr)

    queue = [(name, "") for name in by_name]  # every venv distribution counts; "" = no extra
    seen: set[tuple[str, str]] = set()
    while queue:
        item = queue.pop()
        if item in seen:
            continue
        seen.add(item)
        name, extra = item
        for dist in by_name[name]:
            for raw in dist.requires or []:
                try:
                    req = requirement_cls(raw)
                except Exception as exc:  # packaging.requirements.InvalidRequirement and friends
                    warn(raw, f"cannot be parsed: {exc}")
                    m = _NAME.match(raw)
                    if m:
                        needed.add(_norm(m.group(1)))
                    continue
                if req.marker is not None:
                    try:
                        holds = bool(req.marker.evaluate({"extra": extra}))
                    except Exception as exc:
                        warn(raw, f"marker cannot be evaluated: {exc}")
                        holds = True
                    if not holds:
                        continue
                target = _norm(req.name)
                needed.add(target)
                if target in by_name:
                    queue.extend((target, e) for e in req.extras)
    return needed


def check(lock: dict[str, set[str]], venv: pathlib.Path) -> list[str]:
    requirement_cls = _load_requirement()
    located = []
    for dist in md.distributions():
        name = _norm(dist.metadata["Name"] or "")
        where = pathlib.Path(str(dist.locate_file(""))).resolve()
        located.append((name, dist, where))
    venv_dists = [d for _, d, w in located if _in_venv(w, venv)]
    venv_names = {n for n, _, w in located if _in_venv(w, venv)}
    needed = _needed_names(venv_dists, requirement_cls)
    problems = []
    for name, dist, where in located:
        if name not in lock:
            continue
        resolved = md.distribution(name)  # the copy imports actually get (first on sys.path)
        resolved_at = pathlib.Path(str(resolved.locate_file(""))).resolve()
        if resolved_at != where:
            continue  # a shadowed duplicate; the resolved copy is checked on its own entry
        if not _in_venv(where, venv):
            if name in needed or name in venv_names:
                problems.append(f"{name} {dist.version} resolves from {where}, not the venv")
        elif dist.version not in lock[name]:
            problems.append(f"{name} {dist.version} is not a locked version {sorted(lock[name])}")
    return problems


def main(argv: list[str]) -> int:
    lock_path = pathlib.Path(argv[1] if len(argv) > 1 else "uv.lock")
    venv = pathlib.Path(sys.prefix).resolve()
    if venv == pathlib.Path(sys.base_prefix).resolve():
        print("check_locked_env: not running inside a virtual environment", file=sys.stderr)
        return 2
    try:
        _load_requirement()
    except ImportError as exc:
        print(f"check_locked_env: cannot import 'packaging' ({exc}); refusing to skip the check", file=sys.stderr)
        return 2
    problems = check(locked_versions(lock_path.read_text()), venv)
    for p in problems:
        print(f"::error::{p}", file=sys.stderr)
    if problems:
        return 1
    print(f"locked environment OK ({venv})")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
