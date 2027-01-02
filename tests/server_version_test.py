#!/usr/bin/env python3
#
#  Copyright (C) 2026 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
import json
import pathlib
import re
from importlib.metadata import PackageNotFoundError, version as pkg_version

try:
    import tomllib as toml
except ModuleNotFoundError:
    import tomli as toml

from server import server as srv

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
RELEASE_RE = re.compile(r"^[0-9]{4}(\.[1-9][0-9]?)?$")


def _pyproject_version() -> str:
    with open(REPO_ROOT / "pyproject.toml", "rb") as f:
        return str(toml.load(f)["project"]["version"])


def test_server_info_version_is_the_package_version():
    init = srv.app.create_initialization_options()
    assert init.server_name == "ROS2 MCP"
    assert init.server_version == pkg_version("mcp_server_ros_2")
    assert init.server_version == _pyproject_version()
    assert init.server_version != pkg_version("mcp")


def test_pyproject_and_server_json_versions_match():
    v = _pyproject_version()
    assert RELEASE_RE.match(v), v
    sv = json.loads((REPO_ROOT / "server.json").read_text(encoding="utf-8"))
    assert sv["version"] == v
    oci = [p["identifier"].rsplit(":", 1)[-1] for p in sv.get("packages", []) if p.get("registryType") == "oci"]
    assert oci and all(t.partition("-")[2] == v for t in oci), oci
    changelog = (REPO_ROOT / "CHANGELOG.md").read_text(encoding="utf-8")
    assert f"## {v} " in changelog or f"## {v}\n" in changelog


def test_resolve_version_falls_back_when_not_installed(monkeypatch):
    def _missing(name):
        raise PackageNotFoundError(name)

    monkeypatch.setattr(srv, "_pkg_version", _missing)
    assert srv._resolve_server_version() == _pyproject_version()
