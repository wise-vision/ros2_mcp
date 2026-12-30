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

import gc
import json
import re
from types import SimpleNamespace

import anyio
import pytest
from mcp.server.lowlevel.helper_types import ReadResourceContents
from mcp.server.lowlevel.server import Server, request_ctx
from mcp.shared.memory import create_connected_server_and_client_session

from server import ros2_viewer_app
from server.toolhandler import execute_tool_handler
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
    # Any of these raw would let some HTML or JavaScript parser read the value as markup.
    assert not set("<>&\u2028\u2029") & set(payload)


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
    _resource_html()
    assert _viewer_config_tool()["topicName"] == "/new"


def test_a_config_that_is_not_json_is_not_kept():
    ros2_viewer_app.get_viewer_html({"topicName": object()})
    assert ros2_viewer_app._stored_config_count() == 0


def test_config_of_a_closed_session_is_dropped():
    a = _Session()
    token = _in_session(a)
    try:
        ROS2ViewerApp().run_tool({"topic_name": "/gone"})
    finally:
        request_ctx.reset(token)
    assert ros2_viewer_app._stored_config_count() == 1
    del a
    gc.collect()
    assert ros2_viewer_app._stored_config_count() == 0


def _viewer_server() -> Server:
    """The viewer's tool and resource wired the way server/server.py wires them:
    tools through execute_tool_handler (a worker thread for sync handlers),
    the resource through get_viewer_html_with_last_config, under real MCP sessions."""
    srv = Server("viewer-test")
    handlers = {h.name: h for h in (ROS2ViewerApp(), ROS2ViewerConfig())}

    @srv.list_tools()
    async def _list_tools():
        return [h.get_tool_description() for h in handlers.values()]

    @srv.call_tool()
    async def _call_tool(name, arguments):
        return await execute_tool_handler(handlers[name], arguments)

    @srv.read_resource()
    async def _read_resource(uri):
        html = ros2_viewer_app.get_viewer_html_with_last_config()
        return [ReadResourceContents(content=html, mime_type="text/html;profile=mcp-app")]

    return srv


def test_two_real_mcp_sessions_keep_their_own_viewer_config():
    """Same property as above, through the SDK's own request dispatch and the
    to_thread hop, instead of a hand-set request context."""

    srv = _viewer_server()  # outlives its sessions, like the real server

    async def scenario():
        async with create_connected_server_and_client_session(srv) as a:
            async with create_connected_server_and_client_session(srv) as b:
                await a.call_tool("ros2_viewer_app", {"topic_name": "/a/cam"})
                await b.call_tool("ros2_viewer_app", {"topic_name": "/b/lidar"})

                async def seen(session):
                    res = await session.read_resource("ui://ros2-viewer/app")
                    tool = await session.call_tool("ros2_viewer_config", {})
                    return res.contents[0].text, json.loads(tool.content[0].text)

                html_a, cfg_a = await seen(a)
                html_b, cfg_b = await seen(b)
        assert "/a/cam" in html_a and "/b/lidar" not in html_a
        assert "/b/lidar" in html_b and "/a/cam" not in html_b
        assert cfg_a["topicName"] == "/a/cam"
        assert cfg_b["topicName"] == "/b/lidar"

    anyio.run(scenario)
    gc.collect()
    assert ros2_viewer_app._stored_config_count() == 0, "a closed real session kept its config"
