#
#  Copyright (C) 2025 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#

from mcp.server.lowlevel.server import Server as BaseServer
from mcp.server.sse import SseServerTransport
from mcp.server.stdio import stdio_server
from mcp.server.streamable_http_manager import StreamableHTTPSessionManager
from mcp.server.transport_security import (
    TransportSecurityMiddleware,
    TransportSecuritySettings,
)
from starlette.requests import Request
from starlette.routing import Route, Mount
from starlette.applications import Starlette
from starlette.types import Scope, Receive, Send
import contextlib
import ipaddress
import sys
from collections.abc import AsyncIterator, Sequence

import uvicorn
import anyio


def _is_loopback(host: str) -> bool:
    if host == "localhost":
        return True
    try:
        return ipaddress.ip_address(host.strip("[]")).is_loopback
    except ValueError:
        return False


class TransportMixin:
    def __init__(
        self,
        server: BaseServer,
        *,
        host: str = "127.0.0.1",
        port: int = 8123,
        log_level: str = "info",
        allowed_hosts: Sequence[str] | None = None,
    ):
        self._mcp_server = server
        self._host = host
        self._port = port
        self._log_level = log_level
        self._allowed_hosts = list(allowed_hosts or [])

    async def run_stdio_async(self) -> None:
        async with stdio_server() as (read_stream, write_stream):
            await self._mcp_server.run(
                read_stream,
                write_stream,
                self._mcp_server.create_initialization_options(),
            )

    async def run_sse_async(
        self, sse_path: str = "/sse", message_path: str = "/messages/"
    ) -> None:
        self._warn_if_unauthenticated_bind()
        security_settings = self._transport_security()
        sse = SseServerTransport(message_path, security_settings=security_settings)
        security = TransportSecurityMiddleware(security_settings)

        mcp_server = self._mcp_server

        class _SSEApp:
            """Plain ASGI app: a Starlette endpoint would log a crash after the stream ends."""

            async def __call__(
                self, scope: Scope, receive: Receive, send: Send
            ) -> None:
                # Reject before connect_sse, which sends 4xx and raises (logged as a crash).
                rejection = await security.validate_request(
                    Request(scope, receive), is_post=False
                )
                if rejection is not None:
                    await rejection(scope, receive, send)
                    return
                async with sse.connect_sse(scope, receive, send) as streams:
                    await mcp_server.run(
                        streams[0],
                        streams[1],
                        mcp_server.create_initialization_options(),
                    )

        # Keep debug off so tracebacks are not returned to HTTP callers.
        app = Starlette(
            routes=[
                Route(sse_path, endpoint=_SSEApp(), methods=["GET"]),
                Mount(message_path, app=sse.handle_post_message),
            ],
        )

        config = uvicorn.Config(
            app,
            host=self._host,
            port=self._port,
            log_level=self._log_level.lower(),
        )
        server = uvicorn.Server(config)
        await server.serve()

    def _warn_if_unauthenticated_bind(self) -> None:
        if not _is_loopback(self._host):
            print(
                f"WARNING: ROS2 MCP is listening on {self._host}:{self._port} with no "
                "authentication. Anyone who can reach this port can drive the robot. "
                "Keep it on a private network or behind an authenticating reverse "
                "proxy, and consider --read-only.",
                file=sys.stderr,
            )

    def _transport_security(self) -> TransportSecuritySettings | None:
        """DNS-rebinding protection: explicit allow-list, else localhost-only on loopback, else off."""
        if self._allowed_hosts:
            hosts = list(self._allowed_hosts)
        elif _is_loopback(self._host):
            hosts = ["127.0.0.1:*", "localhost:*", "[::1]:*"]
        else:
            return None
        origins = [f"http://{h}" for h in hosts] + [f"https://{h}" for h in hosts]
        return TransportSecuritySettings(
            enable_dns_rebinding_protection=True,
            allowed_hosts=hosts,
            allowed_origins=origins,
        )

    def build_streamable_http_app(
        self,
        *,
        path: str = "/mcp",
        json_response: bool = False,
        stateless: bool = False,
    ) -> Starlette:
        """Use Route, not Mount: Mount answers POST /mcp with a 307 redirect that MCP clients drop."""
        session_manager = StreamableHTTPSessionManager(
            app=self._mcp_server,
            json_response=json_response,
            stateless=stateless,
            security_settings=self._transport_security(),
        )

        class _StreamableHTTPApp:
            async def __call__(
                self, scope: Scope, receive: Receive, send: Send
            ) -> None:
                await session_manager.handle_request(scope, receive, send)

        @contextlib.asynccontextmanager
        async def lifespan(app: Starlette) -> AsyncIterator[None]:
            async with session_manager.run():
                yield

        return Starlette(
            routes=[Route(path, endpoint=_StreamableHTTPApp())],
            lifespan=lifespan,
        )

    async def run_streamable_http_async(
        self,
        *,
        path: str = "/mcp",
        json_response: bool = False,
        stateless: bool = False,
    ) -> None:
        self._warn_if_unauthenticated_bind()
        app = self.build_streamable_http_app(
            path=path, json_response=json_response, stateless=stateless
        )
        config = uvicorn.Config(
            app,
            host=self._host,
            port=self._port,
            log_level=self._log_level.lower(),
        )
        server = uvicorn.Server(config)
        await server.serve()

    def run(
        self,
        transport: str = "stdio",
        *,
        json_response: bool = False,
        stateless: bool = False,
    ) -> None:
        if transport == "stdio":
            anyio.run(self.run_stdio_async)
        elif transport == "sse":
            anyio.run(lambda: self.run_sse_async())
        elif transport == "streamable-http":
            anyio.run(
                lambda: self.run_streamable_http_async(
                    json_response=json_response, stateless=stateless
                )
            )
        else:
            raise ValueError(f"Unsupported transport: {transport}")
