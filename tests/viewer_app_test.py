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
"""The Viewer App's config: no caller-supplied value can end the inline <script> it is written into, and no
MCP session is served the config another one set.
"""

import asyncio
import gc
import json
import re

import anyio
import pytest
from mcp.shared.memory import create_connected_server_and_client_session

from server import ros2_viewer_app
from server import server as srv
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
    ros2_viewer_app._VIEWER_CONFIGS.clear()
    yield
    ros2_viewer_app._VIEWER_CONFIGS.clear()


@pytest.mark.parametrize("value", HOSTILE)
def test_topic_name_cannot_end_the_config_script(value):
    config = {"topicName": value, "plotFields": [value, "pose.x"]}
    html = ros2_viewer_app.get_viewer_html(config)
    # What an HTML parser hands to JavaScript: up to the first "</script".
    start = html.index(PREFIX) + len(PREFIX)
    payload = html[start : re.compile(r"</script", re.IGNORECASE).search(html, start).start()]
    assert payload.endswith(";")
    assert json.loads(payload[:-1]) == config
    # Any of these raw would let some HTML or JavaScript parser read the value as markup.
    assert not set("<>&\u2028\u2029") & set(payload)


def test_reading_the_page_does_not_undo_a_newer_config(monkeypatch):
    """resources/read runs on the event loop, the viewer tool in a worker thread. A read that
    started before a tool call must not write the older config back."""
    ROS2ViewerApp().run_tool({"topic_name": "/old"})
    real_get = ros2_viewer_app.get_last_viewer_config

    def get_then_tool_call():
        config = real_get()
        monkeypatch.setattr(ros2_viewer_app, "get_last_viewer_config", real_get)
        ROS2ViewerApp().run_tool({"topic_name": "/new"})
        return config

    monkeypatch.setattr(ros2_viewer_app, "get_last_viewer_config", get_then_tool_call)
    ros2_viewer_app.get_viewer_html_with_last_config()
    assert json.loads(ROS2ViewerConfig().run_tool({})[0].text)["topicName"] == "/new"


def test_a_config_that_is_not_json_is_not_kept():
    ros2_viewer_app.get_viewer_html({"topicName": object()})
    assert not ros2_viewer_app._VIEWER_CONFIGS


def test_two_real_mcp_sessions_keep_their_own_viewer_config():
    async def seen(session):
        page = await session.read_resource("ui://ros2-viewer/app")
        config = await session.call_tool("ros2_viewer_config", {})
        return page.contents[0].text, json.loads(config.content[0].text)

    async def scenario():
        async with create_connected_server_and_client_session(srv.app) as a:
            async with create_connected_server_and_client_session(srv.app) as b:
                await a.call_tool("ros2_viewer_app", {"topic_name": "/a/cam"})
                html_b, config_b = await seen(b)
                assert "/a/cam" not in html_b and config_b == {}
                await b.call_tool("ros2_viewer_app", {"topic_name": "/b/lidar"})
                (html_a, config_a), (html_b, config_b) = await seen(a), await seen(b)
        assert "/a/cam" in html_a and "/b/lidar" not in html_a
        assert "/b/lidar" in html_b and "/a/cam" not in html_b
        assert (config_a["topicName"], config_b["topicName"]) == ("/a/cam", "/b/lidar")

    anyio.run(scenario)
    gc.collect()
    assert not ros2_viewer_app._VIEWER_CONFIGS, "a closed session kept its config"


def test_viewer_only_tools_are_marked_on_the_wire():
    tools = {t.name: t.model_dump(by_alias=True, exclude_none=True) for t in asyncio.run(srv.list_tools())}
    marked = {name for name, tool in tools.items() if (tool.get("_meta") or {}).get("ui_only") is True}
    assert marked == {
        "ros2_viewer_config",
        "ros2_stream_start",
        "ros2_stream_next",
        "ros2_stream_next_image",
        "ros2_stream_stop",
    }
