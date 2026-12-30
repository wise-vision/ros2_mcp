#
#  Copyright (C) 2025 wisevision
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
    """Key for calls made outside an MCP request (direct calls, tests)."""


_NO_SESSION = _NoSession()

# The last Viewer App config, per MCP session. Streamable HTTP and SSE serve many
# sessions from one process, and a config holds caller-supplied text, so one
# session must never be served another's. Weak keys: a closed session's entry goes.
_VIEWER_CONFIGS: "weakref.WeakKeyDictionary[object, dict]" = weakref.WeakKeyDictionary()

# Characters that could end or confuse the inline <script> the config is written
# into ("</script", "<!--"). json.dumps already escapes U+2028/U+2029 (ensure_ascii).
_SCRIPT_SAFE = str.maketrans({"<": "\\u003c", ">": "\\u003e", "&": "\\u0026"})


def _read_viewer_html() -> str:
    """
    Load the Viewer App HTML from a packaged resource.

    The UI is built by esbuild (npm run build) which bundles src/*.tsx
    into index.html. The MCP tool returns it as a single embedded HTML resource.
    """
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


def _set_last_viewer_config(config: dict | None) -> None:
    key = _session_key()
    if config:
        _VIEWER_CONFIGS[key] = deepcopy(config)
    else:
        _VIEWER_CONFIGS.pop(key, None)


def get_last_viewer_config() -> dict | None:
    config = _VIEWER_CONFIGS.get(_session_key())
    return deepcopy(config) if config else None


def _reset_viewer_configs() -> None:
    _VIEWER_CONFIGS.clear()


def _stored_config_count() -> int:
    return len(_VIEWER_CONFIGS)


def _render_viewer_html(config: dict) -> str | None:
    """The app page with ``config`` inlined; None if the config is not JSON."""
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
    """The app page; a given config is inlined and remembered for this session."""
    html = _render_viewer_html(config) if config else None
    if html is None:
        return _read_viewer_html()
    _set_last_viewer_config(config)
    return html


def get_viewer_html_with_last_config() -> str:
    # Renders only. Storing the config again could undo a newer one: this runs on the
    # event loop while ros2_viewer_app runs in a worker thread.
    config = get_last_viewer_config()
    return (_render_viewer_html(config) if config else None) or _read_viewer_html()


ROS2_VIEWER_APP_HTML = _read_viewer_html()
