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
"""The history tool is offered only where its message package, ``lora_msgs``, is installed (#70).

Each case runs a fresh interpreter, because the tool set is built on import.
"""

import json
import os
import pathlib
import subprocess
import sys

import pytest

REPO = pathlib.Path(__file__).resolve().parents[1]
HISTORY = "ros2_get_messages_stored_in_influx_data_base"
PROGRAM = """
import asyncio, json
from server import server
names = [t.name for t in asyncio.run(server.list_tools())]
try:
    asyncio.run(server.call_tool("%s", {"topic_name": "/x", "message_type": "std_msgs/msg/String"}))
    error = None
except Exception as e:
    error = str(e)
print("RESULT " + json.dumps({"names": names, "known": list(server.all_tool_handlers()), "error": error}))
""" % HISTORY


def _run(tmp_path, with_package: bool) -> dict:
    env = dict(os.environ, ROS2_MCP_READONLY="0")
    env["PYTHONPATH"] = os.pathsep.join([str(REPO), env.get("PYTHONPATH", "")])
    if with_package:
        for sub, cls in (("srv", "GetMessages"), ("msg", "FullDateTime")):
            d = tmp_path / "lora_msgs" / sub
            d.mkdir(parents=True)
            (d / "__init__.py").write_text(f"class {cls}:\n    pass\n")
        (tmp_path / "lora_msgs" / "__init__.py").write_text("")
        env["PYTHONPATH"] = os.pathsep.join([str(tmp_path), env["PYTHONPATH"]])
    else:
        probe = subprocess.run([sys.executable, "-c", "import lora_msgs"], env=env, capture_output=True, timeout=90)
        if probe.returncode == 0:
            pytest.skip("lora_msgs is installed here")
    out = subprocess.run([sys.executable, "-c", PROGRAM], env=env, cwd=REPO, capture_output=True, text=True, timeout=90)
    lines = [line for line in out.stdout.splitlines() if line.startswith("RESULT ")]
    assert lines, out.stderr[-2000:]
    return json.loads(lines[-1][len("RESULT "):])


def test_the_history_tool_is_not_offered_without_its_message_package(tmp_path):
    result = _run(tmp_path, with_package=False)
    assert set(result["names"]) == set(result["known"]) - {HISTORY}, "only the history tool is missing"
    assert "lora_msgs" in result["error"], "calling it anyway must say what is missing"
    assert "No module named" not in result["error"]


def test_the_history_tool_is_offered_with_its_message_package(tmp_path):
    result = _run(tmp_path, with_package=True)
    assert HISTORY in result["names"]
    assert set(result["names"]) == set(result["known"])
