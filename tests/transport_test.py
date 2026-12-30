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

"""Tests for the transports in server.transport and the CLI in server.main.

The Streamable HTTP tests talk to a real MCP lowlevel server through the real
ASGI app, and one test goes through a real socket with the MCP SDK client, so a
wiring mistake (route type, lifespan, security middleware) fails here rather
than in a user's client. The server under test is a tiny stand-in tool server so
the tests do not depend on ROS 2 graph state.

Spec: https://modelcontextprotocol.io/docs/concepts/transports#streamable-http
"""

import functools
import json
import logging
import socket
import threading
import time
from unittest.mock import MagicMock, patch

import anyio
import httpx
import pytest
import uvicorn
from mcp import types
from mcp.client.session import ClientSession
from mcp.client.sse import sse_client
from mcp.client.streamable_http import streamablehttp_client
from mcp.server.lowlevel.server import Server

from server.main import TRANSPORTS, build_parser
from server.transport import TransportMixin, _is_loopback

ACCEPT = "application/json, text/event-stream"
INIT = {
    "jsonrpc": "2.0",
    "id": 1,
    "method": "initialize",
    "params": {
        "protocolVersion": "2025-06-18",
        "capabilities": {},
        "clientInfo": {"name": "pytest", "version": "0"},
    },
}


def async_test(fn):
    """Run an async test with anyio.run.

    CI sets PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 (ROS's pytest plugins break under
    pytest 9), which also stops the anyio pytest plugin from loading, so
    @pytest.mark.anyio tests fail there with 'async def functions are not
    natively supported'. This wrapper needs no plugin.
    """

    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        anyio.run(functools.partial(fn, *args, **kwargs))

    return wrapper


@pytest.fixture(autouse=True)
def _fresh_sse_starlette_exit_event():
    """sse-starlette keeps one process-global asyncio.Event; each test runs its own
    event loop, so a stale Event raises 'bound to a different event loop'."""
    from sse_starlette.sse import AppStatus

    AppStatus.should_exit_event = None
    yield
    AppStatus.should_exit_event = None


def _echo_server() -> Server:
    srv = Server("transport-test", version="0")

    @srv.list_tools()
    async def _list_tools():
        return [
            types.Tool(
                name="ping",
                description="stand-in tool",
                inputSchema={"type": "object", "properties": {}},
            )
        ]

    return srv


def _mixin(server=None, **kwargs) -> TransportMixin:
    return TransportMixin(server or _echo_server(), **kwargs)


def _body_json(response: httpx.Response) -> dict:
    """Streamable HTTP answers a POST with JSON or a one-event SSE stream."""
    if response.headers["content-type"].startswith("application/json"):
        return response.json()
    data = [l[5:].strip() for l in response.text.splitlines() if l.startswith("data:")]
    return json.loads(data[0])


# --- dispatch -----------------------------------------------------------------


def test_run_dispatches_stdio():
    mixin = _mixin(MagicMock())
    with patch("server.transport.anyio.run") as mock_run:
        mixin.run("stdio")
    mock_run.assert_called_once_with(mixin.run_stdio_async)


@pytest.mark.parametrize("name", ["sse", "streamable-http"])
def test_run_dispatches_http_transports(name):
    mixin = _mixin(MagicMock())
    with patch("server.transport.anyio.run") as mock_run:
        mixin.run(name)
    assert mock_run.call_count == 1
    assert callable(mock_run.call_args[0][0])


def test_run_passes_streamable_options_through():
    mixin = _mixin(MagicMock())
    mixin.run_streamable_http_async = MagicMock(name="run_streamable_http_async")
    with patch("server.transport.anyio.run", side_effect=lambda fn: fn()):
        mixin.run("streamable-http", json_response=True, stateless=True)
    mixin.run_streamable_http_async.assert_called_once_with(
        json_response=True, stateless=True
    )


def test_run_rejects_unknown_transport():
    with pytest.raises(ValueError, match="Unsupported transport"):
        _mixin(MagicMock()).run("carrier-pigeon")


# --- CLI (the real parser, not a copy of it) ------------------------------------


def test_cli_transport_choices_match_dispatch_table():
    assert TRANSPORTS == ["stdio", "sse", "streamable-http"]
    for name in TRANSPORTS:
        assert build_parser().parse_args(["--transport", name]).transport == name


def test_cli_rejects_bogus_transport():
    with pytest.raises(SystemExit):
        build_parser().parse_args(["--transport", "websocket"])


def test_cli_defaults_are_loopback_stdio(monkeypatch):
    for var in (
        "ROS2_MCP_TRANSPORT",
        "ROS2_MCP_HOST",
        "ROS2_MCP_PORT",
        "ROS2_MCP_ALLOWED_HOSTS",
    ):
        monkeypatch.delenv(var, raising=False)
    args = build_parser().parse_args([])
    assert (args.transport, args.host, args.port) == ("stdio", "127.0.0.1", 8123)
    assert args.allowed_host == [] and not args.stateless and not args.json_response


def test_cli_env_vars_configure_the_docker_image(monkeypatch):
    """The Docker CMD cannot take extra arguments, so env vars must be enough."""
    monkeypatch.setenv("ROS2_MCP_TRANSPORT", "streamable-http")
    monkeypatch.setenv("ROS2_MCP_HOST", "0.0.0.0")
    monkeypatch.setenv("ROS2_MCP_PORT", "9000")
    monkeypatch.setenv("ROS2_MCP_ALLOWED_HOSTS", "localhost:*,robot.lan:9000")
    args = build_parser().parse_args([])
    assert args.transport == "streamable-http"
    assert (args.host, args.port) == ("0.0.0.0", 9000)
    assert args.allowed_host == ["localhost:*", "robot.lan:9000"]


@pytest.mark.parametrize(
    "host,expected",
    [
        ("127.0.0.1", True),
        ("127.5.5.5", True),
        ("::1", True),
        ("[::1]", True),
        ("localhost", True),
        ("0.0.0.0", False),
        ("::", False),
        ("192.168.1.10", False),
        ("robot.lan", False),
    ],
)
def test_is_loopback(host, expected):
    assert _is_loopback(host) is expected


# --- Streamable HTTP over the real ASGI app ---------------------------------------


def _client(app, host="127.0.0.1:8123"):
    return httpx.AsyncClient(
        transport=httpx.ASGITransport(app=app),
        base_url=f"http://{host}",
        headers={"Accept": ACCEPT},
    )


@async_test
async def test_post_to_mcp_path_is_handled_without_redirect():
    """A Mount answered POST /mcp with 307 -> /mcp/, which clients may not follow."""
    app = _mixin().build_streamable_http_app()
    async with app.router.lifespan_context(app), _client(app) as client:
        r = await client.post("/mcp", json=INIT, follow_redirects=False)
    assert r.status_code == 200, r.text
    result = _body_json(r)["result"]
    assert result["serverInfo"]["name"] == "transport-test"
    assert result["protocolVersion"] == "2025-06-18"


@async_test
async def test_full_session_initialize_then_list_tools():
    app = _mixin().build_streamable_http_app()
    async with app.router.lifespan_context(app), _client(app) as client:
        r = await client.post("/mcp", json=INIT)
        sid = r.headers["mcp-session-id"]
        headers = {"mcp-session-id": sid, "mcp-protocol-version": "2025-06-18"}
        r = await client.post(
            "/mcp",
            headers=headers,
            json={"jsonrpc": "2.0", "method": "notifications/initialized"},
        )
        assert r.status_code == 202
        r = await client.post(
            "/mcp",
            headers=headers,
            json={"jsonrpc": "2.0", "id": 2, "method": "tools/list"},
        )
        assert [t["name"] for t in _body_json(r)["result"]["tools"]] == ["ping"]
        # DELETE ends the session; reusing the id afterwards is a client error.
        assert (await client.delete("/mcp", headers=headers)).status_code == 200
        r = await client.post(
            "/mcp",
            headers=headers,
            json={"jsonrpc": "2.0", "id": 3, "method": "tools/list"},
        )
        assert r.status_code == 404


@async_test
async def test_json_response_mode_returns_plain_json():
    app = _mixin().build_streamable_http_app(json_response=True)
    async with app.router.lifespan_context(app), _client(app) as client:
        r = await client.post("/mcp", json=INIT)
    assert r.headers["content-type"].startswith("application/json")
    assert r.json()["result"]["serverInfo"]["name"] == "transport-test"


@async_test
async def test_stateless_mode_issues_no_session_id():
    app = _mixin().build_streamable_http_app(stateless=True)
    async with app.router.lifespan_context(app), _client(app) as client:
        r = await client.post("/mcp", json=INIT)
        assert r.status_code == 200
        assert "mcp-session-id" not in r.headers
        # Any request stands alone: no handshake or session header required.
        r = await client.post(
            "/mcp", json={"jsonrpc": "2.0", "id": 2, "method": "tools/list"}
        )
    assert [t["name"] for t in _body_json(r)["result"]["tools"]] == ["ping"]


@async_test
async def test_custom_path_and_unmounted_paths_404():
    app = _mixin().build_streamable_http_app(path="/rpc")
    async with app.router.lifespan_context(app), _client(app) as client:
        assert (await client.post("/rpc", json=INIT)).status_code == 200
        assert (await client.post("/mcp", json=INIT)).status_code == 404
        assert (await client.get("/definitely-not-mounted")).status_code == 404


@async_test
async def test_get_without_session_is_a_client_error_not_a_crash():
    app = _mixin().build_streamable_http_app()
    async with app.router.lifespan_context(app), _client(app) as client:
        r = await client.get("/mcp")
    assert 400 <= r.status_code < 500


# --- DNS-rebinding protection -----------------------------------------------------


@async_test
@pytest.mark.parametrize("bind", ["127.0.0.1", "localhost", "::1"])
async def test_loopback_bind_rejects_foreign_host_header(bind):
    app = _mixin(host=bind).build_streamable_http_app()
    async with app.router.lifespan_context(app):
        async with _client(app, host="evil.example") as bad:
            assert (await bad.post("/mcp", json=INIT)).status_code == 421
        async with _client(app, host="localhost:8123") as good:
            assert (await good.post("/mcp", json=INIT)).status_code == 200


@async_test
async def test_loopback_bind_rejects_foreign_origin():
    app = _mixin(host="127.0.0.1").build_streamable_http_app()
    async with app.router.lifespan_context(app), _client(app) as client:
        r = await client.post(
            "/mcp", json=INIT, headers={"Origin": "https://evil.example"}
        )
        assert r.status_code == 403
        r = await client.post(
            "/mcp", json=INIT, headers={"Origin": "http://localhost:3000"}
        )
        assert r.status_code == 200


@async_test
async def test_explicit_allowed_hosts_apply_to_a_wildcard_bind():
    app = _mixin(
        host="0.0.0.0", allowed_hosts=["robot.lan:8123"]
    ).build_streamable_http_app()
    async with app.router.lifespan_context(app):
        async with _client(app, host="robot.lan:8123") as good:
            assert (await good.post("/mcp", json=INIT)).status_code == 200
        async with _client(app, host="evil.example") as bad:
            assert (await bad.post("/mcp", json=INIT)).status_code == 421


@async_test
async def test_wildcard_bind_without_allow_list_is_unchecked():
    """Documented limit: we cannot guess the right Host for a container/LAN bind."""
    app = _mixin(host="0.0.0.0").build_streamable_http_app()
    async with app.router.lifespan_context(app):
        async with _client(app, host="robot.lan:8123") as client:
            assert (await client.post("/mcp", json=INIT)).status_code == 200


class _NoServe:
    """Stands in for uvicorn.Server so run_streamable_http_async returns at once."""

    def __init__(self, config):
        pass

    async def serve(self):
        return None


def test_non_loopback_bind_prints_no_auth_warning(capsys):
    with patch("server.transport.uvicorn.Server", _NoServe):
        anyio.run(_mixin(host="0.0.0.0").run_streamable_http_async)
    assert "no authentication" in capsys.readouterr().err


def test_loopback_bind_prints_no_warning(capsys):
    with patch("server.transport.uvicorn.Server", _NoServe):
        anyio.run(_mixin(host="127.0.0.1").run_streamable_http_async)
    assert capsys.readouterr().err == ""


# --- legacy SSE: same DNS-rebinding protection as Streamable HTTP --------------------


class _CaptureServe(_NoServe):
    """Stands in for uvicorn.Server and keeps the ASGI app it was asked to serve."""

    apps: list = []

    def __init__(self, config):
        _CaptureServe.apps.append(config.app)


async def _sse_app_async(**kwargs):
    """The app run_sse_async really serves, captured instead of bound to a port."""
    _CaptureServe.apps = []
    with patch("server.transport.uvicorn.Server", _CaptureServe):
        await _mixin(**kwargs).run_sse_async()
    return _CaptureServe.apps[0]


def _sse_app(**kwargs):
    return anyio.run(functools.partial(_sse_app_async, **kwargs))


async def _sse_get_status(client, **kwargs):
    """Status of GET /sse; an accepted stream never ends, so it is reported as such."""
    try:
        with anyio.fail_after(5):
            return (await client.get("/sse", **kwargs)).status_code
    except TimeoutError:
        return "accepted: event stream opened"


# POST /messages/ without a session id passes the security check and then fails
# with 400; a rejected Host fails first with 421, a rejected Origin with 403.
# GET /sse is only probed with rejected headers: an accepted one streams forever.


@async_test
@pytest.mark.parametrize("bind", ["127.0.0.1", "localhost", "::1"])
async def test_sse_loopback_bind_rejects_foreign_host_header(bind):
    app = await _sse_app_async(host=bind)
    async with _client(app, host="evil.example") as bad:
        assert await _sse_get_status(bad) == 421
        assert (await bad.post("/messages/", json=INIT)).status_code == 421
    async with _client(app, host="localhost:8123") as good:
        assert (await good.post("/messages/", json=INIT)).status_code == 400


@async_test
async def test_sse_loopback_bind_rejects_foreign_origin():
    app = await _sse_app_async(host="127.0.0.1")
    async with _client(app) as client:
        evil = {"Origin": "https://evil.example"}
        assert await _sse_get_status(client, headers=evil) == 403
        r = await client.post("/messages/", json=INIT, headers=evil)
        assert r.status_code == 403
        r = await client.post(
            "/messages/", json=INIT, headers={"Origin": "http://localhost:3000"}
        )
        assert r.status_code == 400


@async_test
async def test_sse_explicit_allowed_hosts_apply_to_a_wildcard_bind():
    app = await _sse_app_async(host="0.0.0.0", allowed_hosts=["robot.lan:8123"])
    async with _client(app, host="robot.lan:8123") as good:
        assert (await good.post("/messages/", json=INIT)).status_code == 400
    async with _client(app, host="evil.example") as bad:
        assert await _sse_get_status(bad) == 421
        assert (await bad.post("/messages/", json=INIT)).status_code == 421


@async_test
async def test_sse_wildcard_bind_without_allow_list_is_unchecked():
    """Same documented limit as Streamable HTTP."""
    app = await _sse_app_async(host="0.0.0.0")
    async with _client(app, host="robot.lan:8123") as client:
        assert (await client.post("/messages/", json=INIT)).status_code == 400


def test_sse_app_does_not_send_tracebacks_to_clients():
    assert _sse_app(host="127.0.0.1").debug is False


def test_sse_non_loopback_bind_prints_no_auth_warning(capsys):
    _sse_app(host="0.0.0.0")
    assert "no authentication" in capsys.readouterr().err


def test_sse_loopback_bind_prints_no_warning(capsys):
    _sse_app(host="127.0.0.1")
    assert capsys.readouterr().err == ""


# --- real socket + the MCP SDK client ----------------------------------------------


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@async_test
async def test_sdk_client_over_a_real_socket():
    """What an actual MCP client does: connect, handshake, list tools, close."""
    port = _free_port()
    mixin = _mixin(host="127.0.0.1", port=port)
    config = uvicorn.Config(
        mixin.build_streamable_http_app(),
        host="127.0.0.1",
        port=port,
        log_level="warning",
    )
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()
    try:
        for _ in range(100):
            if server.started:
                break
            time.sleep(0.05)
        assert server.started, "uvicorn did not start"
        url = f"http://127.0.0.1:{port}/mcp"
        with anyio.fail_after(20):
            async with streamablehttp_client(url) as (read, write, _get_session_id):
                async with ClientSession(read, write) as session:
                    await session.initialize()
                    tools = await session.list_tools()
        assert [t.name for t in tools.tools] == ["ping"]
    finally:
        server.should_exit = True
        thread.join(timeout=10)


class _Records(logging.Handler):
    def __init__(self):
        super().__init__(level=logging.ERROR)
        self.records = []

    def emit(self, record):
        self.records.append(record)


@async_test
@pytest.mark.parametrize("hostile", [False, True])
async def test_sdk_client_over_sse_on_a_real_socket_and_a_clean_disconnect(hostile):
    """Legacy SSE end to end: the DNS-rebinding check lets a localhost client in,
    turns a foreign Host away with 421, and neither a client hanging up nor a
    rejection is logged as a server crash."""
    port = _free_port()
    app = await _sse_app_async(host="127.0.0.1", port=port)
    config = uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning")
    # uvicorn.Config runs dictConfig: it stops propagation on uvicorn's loggers
    # and drops their handlers, so attach after it, to the logger that reports
    # "Exception in ASGI application" itself.
    errors = _Records()
    logging.getLogger("uvicorn.error").addHandler(errors)
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()
    try:
        for _ in range(100):
            if server.started:
                break
            time.sleep(0.05)
        assert server.started, "uvicorn did not start"
        if hostile:
            async with httpx.AsyncClient() as client:
                r = await client.get(
                    f"http://127.0.0.1:{port}/sse",
                    headers={"Host": f"evil.example:{port}"},
                    timeout=5,
                )
            assert r.status_code == 421
        else:
            with anyio.fail_after(20):
                async with sse_client(f"http://127.0.0.1:{port}/sse") as (read, write):
                    async with ClientSession(read, write) as session:
                        await session.initialize()
                        tools = await session.list_tools()
            assert [t.name for t in tools.tools] == ["ping"]
        await anyio.sleep(0.5)  # let the server finish the closed request
    finally:
        server.should_exit = True
        thread.join(timeout=10)
        logging.getLogger("uvicorn.error").removeHandler(errors)
    assert not errors.records, errors.records[0].getMessage()


@async_test
async def test_an_sse_stream_the_server_ends_is_not_logged_as_a_crash(monkeypatch):
    """The other way round: the session ends while the client is still connected (as on
    a server shutdown). The stream already is the response; nothing may follow it."""

    async def ends_by_itself(_self, _read_stream, write_stream, *_args, **_kwargs):
        await anyio.sleep(0.2)
        await write_stream.aclose()  # what a real session does when it ends

    monkeypatch.setattr(Server, "run", ends_by_itself)
    port = _free_port()
    app = await _sse_app_async(host="127.0.0.1", port=port)
    config = uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning")
    errors = _Records()
    logging.getLogger("uvicorn.error").addHandler(errors)
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()
    try:
        for _ in range(100):
            if server.started:
                break
            time.sleep(0.05)
        assert server.started, "uvicorn did not start"
        async with httpx.AsyncClient() as client:
            async with client.stream("GET", f"http://127.0.0.1:{port}/sse", timeout=5) as r:
                assert r.status_code == 200
                body = "".join([line async for line in r.aiter_lines()])
        assert "/messages/" in body
        await anyio.sleep(0.5)
    finally:
        server.should_exit = True
        thread.join(timeout=10)
        logging.getLogger("uvicorn.error").removeHandler(errors)
    assert not errors.records, errors.records[0].getMessage()
