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

import contextlib
import functools
import json
import logging
import socket
import threading
from types import SimpleNamespace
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
from ros_helpers import wait_for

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


# CI sets PYTEST_DISABLE_PLUGIN_AUTOLOAD=1, so @pytest.mark.anyio cannot load.
def async_test(fn):
    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        anyio.run(functools.partial(fn, *args, **kwargs))

    return wrapper


@pytest.fixture(autouse=True)
def _fresh_sse_starlette_exit_event():
    # sse-starlette caches one process-global asyncio.Event across event loops.
    from sse_starlette.sse import AppStatus

    AppStatus.should_exit_event = None
    yield
    AppStatus.should_exit_event = None


def _echo_server() -> Server:
    srv = Server("transport-test", version="0")

    @srv.list_tools()
    async def _list_tools():
        return [types.Tool(name="ping", description="stand-in tool", inputSchema={"type": "object", "properties": {}})]

    return srv


def _mixin(server=None, **kwargs) -> TransportMixin:
    return TransportMixin(server or _echo_server(), **kwargs)


def _body_json(response: httpx.Response) -> dict:
    if response.headers["content-type"].startswith("application/json"):
        return response.json()
    data = [l[5:].strip() for l in response.text.splitlines() if l.startswith("data:")]
    return json.loads(data[0])


def _client(app, host="127.0.0.1:8123"):
    return httpx.AsyncClient(
        transport=httpx.ASGITransport(app=app), base_url=f"http://{host}", headers={"Accept": ACCEPT}
    )


async def _nop():
    return None


async def _captured_app(coro_fn):
    apps = []
    with patch("server.transport.uvicorn.Server", lambda cfg: apps.append(cfg.app) or SimpleNamespace(serve=_nop)):
        await coro_fn()
    return apps[0]


async def _sse_app(**kwargs):
    return await _captured_app(_mixin(**kwargs).run_sse_async)


async def _sse_get_status(client, **kwargs):
    try:
        with anyio.fail_after(5):
            return (await client.get("/sse", **kwargs)).status_code
    except TimeoutError:
        return "accepted: event stream opened"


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
    assert mock_run.call_count == 1 and callable(mock_run.call_args[0][0])


def test_run_passes_streamable_options_through():
    mixin = _mixin(MagicMock())
    mixin.run_streamable_http_async = MagicMock(name="run_streamable_http_async")
    with patch("server.transport.anyio.run", side_effect=lambda fn: fn()):
        mixin.run("streamable-http", json_response=True, stateless=True)
    mixin.run_streamable_http_async.assert_called_once_with(json_response=True, stateless=True)


def test_run_rejects_unknown_transport():
    with pytest.raises(ValueError, match="Unsupported transport"):
        _mixin(MagicMock()).run("carrier-pigeon")


def test_cli_transport_choices_match_dispatch_table():
    assert TRANSPORTS == ["stdio", "sse", "streamable-http"]
    for name in TRANSPORTS:
        assert build_parser().parse_args(["--transport", name]).transport == name


def test_cli_rejects_bogus_transport():
    with pytest.raises(SystemExit):
        build_parser().parse_args(["--transport", "websocket"])


def test_cli_defaults_are_loopback_stdio(monkeypatch):
    for var in ("ROS2_MCP_TRANSPORT", "ROS2_MCP_HOST", "ROS2_MCP_PORT", "ROS2_MCP_ALLOWED_HOSTS"):
        monkeypatch.delenv(var, raising=False)
    args = build_parser().parse_args([])
    assert (args.transport, args.host, args.port) == ("stdio", "127.0.0.1", 8123)
    assert args.allowed_host == [] and not args.stateless and not args.json_response


def test_cli_env_vars_configure_the_docker_image(monkeypatch):
    monkeypatch.setenv("ROS2_MCP_TRANSPORT", "streamable-http")
    monkeypatch.setenv("ROS2_MCP_HOST", "0.0.0.0")
    monkeypatch.setenv("ROS2_MCP_PORT", "9000")
    monkeypatch.setenv("ROS2_MCP_ALLOWED_HOSTS", "localhost:*,robot.lan:9000")
    args = build_parser().parse_args([])
    assert (args.transport, args.host, args.port) == ("streamable-http", "0.0.0.0", 9000)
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


@async_test
async def test_post_to_mcp_path_is_handled_without_redirect():
    app = _mixin().build_streamable_http_app()
    async with app.router.lifespan_context(app), _client(app) as client:
        r = await client.post("/mcp", json=INIT, follow_redirects=False)
    assert r.status_code == 200, r.text
    result = _body_json(r)["result"]
    assert result["serverInfo"]["name"] == "transport-test" and result["protocolVersion"] == "2025-06-18"


@async_test
async def test_full_session_initialize_then_list_tools():
    app = _mixin().build_streamable_http_app()
    async with app.router.lifespan_context(app), _client(app) as client:
        sid = (await client.post("/mcp", json=INIT)).headers["mcp-session-id"]
        headers = {"mcp-session-id": sid, "mcp-protocol-version": "2025-06-18"}
        assert (
            await client.post("/mcp", headers=headers, json={"jsonrpc": "2.0", "method": "notifications/initialized"})
        ).status_code == 202
        r = await client.post("/mcp", headers=headers, json={"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
        assert [t["name"] for t in _body_json(r)["result"]["tools"]] == ["ping"]
        assert (await client.delete("/mcp", headers=headers)).status_code == 200
        assert (
            await client.post("/mcp", headers=headers, json={"jsonrpc": "2.0", "id": 3, "method": "tools/list"})
        ).status_code == 404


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
        assert r.status_code == 200 and "mcp-session-id" not in r.headers
        r = await client.post("/mcp", json={"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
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
        assert 400 <= (await client.get("/mcp")).status_code < 500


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
        assert (await client.post("/mcp", json=INIT, headers={"Origin": "https://evil.example"})).status_code == 403
        assert (await client.post("/mcp", json=INIT, headers={"Origin": "http://localhost:3000"})).status_code == 200


@async_test
async def test_explicit_allowed_hosts_apply_to_a_wildcard_bind():
    app = _mixin(host="0.0.0.0", allowed_hosts=["robot.lan:8123"]).build_streamable_http_app()
    async with app.router.lifespan_context(app):
        async with _client(app, host="robot.lan:8123") as good:
            assert (await good.post("/mcp", json=INIT)).status_code == 200
        async with _client(app, host="evil.example") as bad:
            assert (await bad.post("/mcp", json=INIT)).status_code == 421


@async_test
async def test_wildcard_bind_without_allow_list_is_unchecked():
    app = _mixin(host="0.0.0.0").build_streamable_http_app()
    async with app.router.lifespan_context(app), _client(app, host="robot.lan:8123") as client:
        assert (await client.post("/mcp", json=INIT)).status_code == 200


@pytest.mark.parametrize("method", ["run_streamable_http_async", "run_sse_async"])
@pytest.mark.parametrize("host,warns", [("0.0.0.0", True), ("127.0.0.1", False)])
def test_non_loopback_bind_prints_no_auth_warning(capsys, method, host, warns):
    anyio.run(_captured_app, getattr(_mixin(host=host), method))
    err = capsys.readouterr().err
    assert ("no authentication" in err) if warns else (err == "")


@async_test
async def test_sse_loopback_bind_rejects_foreign_host_header():
    app = await _sse_app(host="127.0.0.1")
    async with _client(app, host="evil.example") as bad:
        assert await _sse_get_status(bad) == 421
        assert (await bad.post("/messages/", json=INIT)).status_code == 421
    async with _client(app, host="localhost:8123") as good:
        assert (await good.post("/messages/", json=INIT)).status_code == 400


@async_test
async def test_sse_loopback_bind_rejects_foreign_origin():
    app = await _sse_app(host="127.0.0.1")
    async with _client(app) as client:
        evil = {"Origin": "https://evil.example"}
        assert await _sse_get_status(client, headers=evil) == 403
        assert (await client.post("/messages/", json=INIT, headers=evil)).status_code == 403
        assert (
            await client.post("/messages/", json=INIT, headers={"Origin": "http://localhost:3000"})
        ).status_code == 400


@async_test
async def test_sse_explicit_allowed_hosts_apply_to_a_wildcard_bind():
    app = await _sse_app(host="0.0.0.0", allowed_hosts=["robot.lan:8123"])
    async with _client(app, host="robot.lan:8123") as good:
        assert (await good.post("/messages/", json=INIT)).status_code == 400
    async with _client(app, host="evil.example") as bad:
        assert await _sse_get_status(bad) == 421
        assert (await bad.post("/messages/", json=INIT)).status_code == 421


@async_test
async def test_sse_wildcard_bind_without_allow_list_is_unchecked():
    app = await _sse_app(host="0.0.0.0")
    async with _client(app, host="robot.lan:8123") as client:
        assert (await client.post("/messages/", json=INIT)).status_code == 400


@async_test
async def test_sse_app_does_not_send_tracebacks_to_clients():
    assert (await _sse_app(host="127.0.0.1")).debug is False


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class _Records(logging.Handler):
    def __init__(self):
        super().__init__(level=logging.ERROR)
        self.records = []

    def emit(self, record):
        self.records.append(record)


@contextlib.contextmanager
def _served(app):
    port = _free_port()
    config = uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning")
    # Attach after uvicorn.Config, which runs dictConfig and clears uvicorn's handlers.
    errors = _Records()
    logging.getLogger("uvicorn.error").addHandler(errors)
    server = uvicorn.Server(config)
    thread = threading.Thread(target=server.run, daemon=True)
    thread.start()
    try:
        wait_for(lambda: server.started, "uvicorn started")
        yield f"http://127.0.0.1:{port}"
    finally:
        server.should_exit = True
        thread.join(timeout=10)
        logging.getLogger("uvicorn.error").removeHandler(errors)
    assert not thread.is_alive(), "uvicorn did not stop"
    assert not errors.records, errors.records[0].getMessage()


@async_test
async def test_sdk_client_over_a_real_socket():
    with _served(_mixin(host="127.0.0.1").build_streamable_http_app()) as base:
        with anyio.fail_after(20):
            async with streamablehttp_client(f"{base}/mcp") as (read, write, _get_session_id):
                async with ClientSession(read, write) as session:
                    await session.initialize()
                    tools = await session.list_tools()
        assert [t.name for t in tools.tools] == ["ping"]


@async_test
@pytest.mark.parametrize("hostile", [False, True])
async def test_sdk_client_over_sse_on_a_real_socket_and_a_clean_disconnect(hostile):
    with _served(await _sse_app(host="127.0.0.1")) as base:
        if hostile:
            async with httpx.AsyncClient() as client:
                r = await client.get(f"{base}/sse", headers={"Host": "evil.example"}, timeout=5)
            assert r.status_code == 421
        else:
            with anyio.fail_after(20):
                async with sse_client(f"{base}/sse") as (read, write):
                    async with ClientSession(read, write) as session:
                        await session.initialize()
                        tools = await session.list_tools()
            assert [t.name for t in tools.tools] == ["ping"]


@async_test
async def test_an_sse_stream_the_server_ends_is_not_logged_as_a_crash(monkeypatch):
    async def ends_by_itself(_self, _read_stream, write_stream, *_args, **_kwargs):
        await anyio.sleep(0.2)
        await write_stream.aclose()

    monkeypatch.setattr(Server, "run", ends_by_itself)
    with _served(await _sse_app(host="127.0.0.1")) as base:
        async with httpx.AsyncClient() as client:
            async with client.stream("GET", f"{base}/sse", timeout=5) as r:
                assert r.status_code == 200
                body = "".join([line async for line in r.aiter_lines()])
        assert "/messages/" in body
