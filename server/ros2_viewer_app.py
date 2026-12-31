#
#  Copyright (C) 2026 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
from __future__ import annotations

from copy import deepcopy
from importlib import resources
import json
import logging
import weakref

from mcp.server.lowlevel.server import request_ctx


class _NoSession:
    """Sentinel key outside an MCP request (WeakKeyDictionary rejects plain object())."""


_NO_SESSION = _NoSession()

# Per-session viewer config; weak keys drop closed sessions and prevent cross-session leaks.
_VIEWER_CONFIGS: "weakref.WeakKeyDictionary[object, dict]" = weakref.WeakKeyDictionary()

# Escape characters that could break out of inline <script> (json.dumps escapes U+2028/U+2029).
_SCRIPT_SAFE = str.maketrans({"<": "\\u003c", ">": "\\u003e", "&": "\\u0026"})


def _read_viewer_html() -> str:
    base = resources.files("server").joinpath("ui", "ros2_viewer_app")
    try:
        return base.joinpath("index.html").read_text(encoding="utf-8")
    except FileNotFoundError:
        logging.getLogger(__name__).warning(
            "ROS 2 Viewer UI index.html not found. Falling back to template placeholder."
        )
        try:
            template = base.joinpath("index.template.html").read_text(encoding="utf-8")
        except FileNotFoundError:
            return (
                "<!doctype html><html><head><meta charset=\"utf-8\" />"
                "<title>ROS 2 Viewer</title></head><body>"
                "<pre>ROS 2 Viewer UI not built. Run npm install && npm run build "
                "in server/ui/ros2_viewer_app.</pre></body></html>"
            )
        fallback_script = (
            "document.body.innerHTML = "
            "\"<div style='font-family: sans-serif; padding: 16px;'>\" + "
            "\"ROS 2 Viewer UI not built. Run <code>npm install</code> and "
            "<code>npm run build</code> in <code>server/ui/ros2_viewer_app</code>.\" + "
            "\"</div>\";"
        )
        return template.replace("/*__APP_JS__*/", fallback_script)


def _session_key() -> object:
    try:
        return request_ctx.get().session
    except LookupError:
        return _NO_SESSION


def get_last_viewer_config() -> dict | None:
    config = _VIEWER_CONFIGS.get(_session_key())
    return deepcopy(config) if config else None


def _render_viewer_html(config: dict) -> str | None:
    try:
        payload = json.dumps(config, separators=(",", ":")).translate(_SCRIPT_SAFE)
    except TypeError:
        return None
    html = _read_viewer_html()
    snippet = f"<script>window.__ROS2_VIEWER_CONFIG__={payload};</script>"
    idx = html.find("<script")
    if idx == -1:
        return html + snippet
    return html[:idx] + snippet + html[idx:]


def get_viewer_html(config: dict | None = None) -> str:
    html = _render_viewer_html(config) if config else None
    if html is None:
        return _read_viewer_html()
    _VIEWER_CONFIGS[_session_key()] = deepcopy(config)
    return html


def get_viewer_html_with_last_config() -> str:
    # Render only: storing here would race with ros2_viewer_app in a worker thread.
    config = get_last_viewer_config()
    return (_render_viewer_html(config) if config else None) or _read_viewer_html()
