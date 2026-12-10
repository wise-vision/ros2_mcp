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

"""The Viewer App's inline config script and where the last config is kept.

ros2_viewer_app writes caller-supplied values (topic name, plot fields) into an
inline <script> of the app HTML, and the ui://ros2-viewer/app resource serves
the last config again. Two properties:

* No value can end that <script> early: an HTML parser ends script data at the
  first "</script", whatever the JavaScript around it means.
* One MCP session never sees the config another session set (Streamable HTTP
  and SSE serve many sessions from one process).
"""

import json
import re
from types import SimpleNamespace

import pytest
from mcp.server.lowlevel.server import request_ctx

from server import ros2_viewer_app
from server.tools_ros2_viewer import ROS2ViewerApp, ROS2ViewerConfig

PREFIX = "<script>window.__ROS2_VIEWER_CONFIG__="

HOSTILE = [
    "</script><img src=x onerror=alert(1)>",
    "</SCRIPT ><svg onload=alert(1)>",
    "<!--<script>",
    "a&b \u2028 \u2029 'quote' \"dq\"",
]


@pytest.fixture(autouse=True)
def _no_leftover_config():
    ros2_viewer_app._reset_viewer_configs()
    yield
    ros2_viewer_app._reset_viewer_configs()


def _config_script_payload(html: str) -> str:
    """What an HTML parser hands to JavaScript: up to the first '</script'."""
    start = html.index(PREFIX) + len(PREFIX)
    end = re.compile(r"</script", re.IGNORECASE).search(html, start).start()
    return html[start:end]


@pytest.mark.parametrize("value", HOSTILE)
def test_topic_name_cannot_end_the_config_script(value):
    config = {"topicName": value, "plotFields": [value, "pose.x"]}
    payload = _config_script_payload(ros2_viewer_app.get_viewer_html(config))
    assert payload.endswith(";")
    assert json.loads(payload[:-1]) == config
    assert "<!--" not in payload


class _Session:
    """Stands in for mcp's ServerSession: a plain, weak-referenceable object."""


def _in_session(session):
    return request_ctx.set(SimpleNamespace(session=session))


def _resource_html() -> str:
    return ros2_viewer_app.get_viewer_html_with_last_config()


def _viewer_config_tool() -> dict:
    return json.loads(ROS2ViewerConfig().run_tool({})[0].text)


def test_a_session_does_not_see_another_sessions_viewer_config():
    a, b = _Session(), _Session()
    token = _in_session(a)
    try:
        ROS2ViewerApp().run_tool({"topic_name": "/session_a/camera"})
        assert "/session_a/camera" in _resource_html()
        assert _viewer_config_tool()["topicName"] == "/session_a/camera"
    finally:
        request_ctx.reset(token)

    token = _in_session(b)
    try:
        assert "/session_a/camera" not in _resource_html()
        assert _viewer_config_tool() == {}
        ROS2ViewerApp().run_tool({"topic_name": "/session_b/lidar"})
    finally:
        request_ctx.reset(token)

    token = _in_session(a)
    try:
        assert _viewer_config_tool()["topicName"] == "/session_a/camera"
    finally:
        request_ctx.reset(token)


def test_config_of_a_closed_session_is_dropped():
    a = _Session()
    token = _in_session(a)
    try:
        ROS2ViewerApp().run_tool({"topic_name": "/gone"})
    finally:
        request_ctx.reset(token)
    del a
    import gc

    gc.collect()
    assert ros2_viewer_app._stored_config_count() == 0
