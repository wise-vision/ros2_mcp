# Changelog

All notable changes to ROS2 MCP are recorded here. Releases are tagged `YYMM`.

## 2612 (2026-12-31)

### Added
- ROS 2 Lyrical Luth (LTS) full support and Docker images, plus best-effort `:rolling` images.
- Release-based multi-arch (`amd64`/`arm64`) Docker tags: immutable `:<distro>-<YYMM>` (and `YYMM.N`), floating `:<distro>` (rebuilt weekly), `:<distro>-main`, and `:latest` (`:lyrical`).
- Optional `timeout_sec` parameter on `ros2_service_call` (default 30 s).
- `ros2_topic_publish` now reports `subscribers` and `acknowledged` (with a `warning` if reliable subscribers do not confirm within 5 s).
- `ros2_topic_subscribe` and `ros2_subscribe_multiple_topics` wait for publishers before starting the receive window and report `discovery_wait_s` and `publisher_count`, controlled by `MCP_ROS_SUBSCRIBE_DISCOVERY_SEC` (default 5 s; #71, builds on #89 by @onlyslime).

### Changed
- **Breaking:** `:<distro>` Docker tags now track the latest release instead of `main` (use `:<distro>-main` for unreleased code); `server.json` pins `:jazzy-2612`.
- **Breaking:** Docker images no longer include `python3-pip`, `build-essential`, `python3-colcon-common-extensions` or `action-tutorials-interfaces`; derived images must install what they need.
- **Breaking:** Timed publishing (`ros2_topic_publish`, `ros2_publish_multiple_topics`) caps `duration` at 300 s and `frequency` at 1000 Hz.
- **Breaking (Python API):** `publish_to_topic` and `publish_multiple_topics` are now coroutines.
- `ros2_get_messages_stored_in_influx_data_base` is only listed when `lora_msgs` is installed (included in the Docker images) and reports the missing package if called without it (#70).
- In containers, the first tool call waits at least 3.5 s for DDS discovery (`MCP_ROS_DISCOVERY_DELAY_SEC`).

### Fixed
- Same-host Docker setups now receive Fast DDS messages (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`).
- Timed publishes no longer block other tool calls (#77), never burst faster than requested, and return `status: "stopped"` with `stopped_by` when superseded or cancelled (`cancel_active_publish` also stops multi-topic publishes cleanly).
- Single publishes wait for reliable-subscriber acknowledgement (up to 5 s) and allow a short settle window for best-effort subscribers so early or stop messages are not lost.
- Subscribe tools reject negative or infinite durations, match late-joining publishers' QoS, and work reliably on Humble.
- `ros2_service_call` handles relative and remapped names, times out instead of hanging forever, and returns clear errors for unknown services or types.
- Action tools now return and accept `goal_id`, support `ros2_action_request_result`, honor action remappings (including on Humble), reject non-positive or infinite timeouts, time out instead of hanging, and report `cancel_confirmed` when cancelling on error.
- Concurrent service, action and publish calls no longer interfere with each other, leak nodes or clients, or corrupt default QoS profiles.
- ROS 2 Viewer App exposes `ui_only` metadata, plots streamed fields, restarts or stops streams cleanly when switching views or clicking Stop, and closes sessions when closed.

### Security
- SSE transport now enforces `Host` and `Origin` checks (honoring `--allowed-host` / `ROS2_MCP_ALLOWED_HOSTS`), disables Starlette debug tracebacks, and warns on non-loopback binds.
- ROS 2 Viewer App escapes inline config markup (`<`, `>`, `&`), scopes saved config per MCP session, and accepts tool replies only from its host window.
- `sensor_msgs/CompressedImage` decoding is restricted to JPEG and PNG.
- Updated dependencies with known vulnerabilities (`mcp>=1.30.0`, `certifi`, `pillow`; Humble stays on Pillow 12.3, the last one for Python 3.10).

## 2610 (2026-09-29)

### Added
- **Former Pro tools are now free and open source under MPL-2.0**, in the main package, with no licence key:
  - `ros2_subscribe_multiple_topics`: subscribe to several topics at once; `Image`/`CompressedImage` returned as PNG.
  - `ros2_publish_multiple_topics`: publish to several topics at a set frequency and duration.
  - `ros2_get_map_as_image`: `nav_msgs/OccupancyGrid` as a PNG.
  - `ros2_get_pointcloud_as_bev`: `sensor_msgs/PointCloud2` as a bird's-eye-view PNG.
- **Read-only mode**: `ROS2_MCP_READONLY=1` or `--read-only`. Tools that publish, call services or send/cancel
  action goals (`ros2_topic_publish`, `ros2_publish_multiple_topics`, `ros2_service_call`, `ros2_send_action_goal`,
  `ros2_cancel_action_goal`) are not registered: they are absent from `list_tools` and calling one is an unknown-tool error.
- `server/tool_safety.py`: every tool is classified read-only or mutating; a test fails on an unclassified tool.
- CI runs the test suite on both ROS 2 Humble and Jazzy.

### Changed
- Product renamed to **ROS2 MCP** (README, package description, MCP `serverInfo` name, Docker labels, `server.json` title).
  The repository slug `ros2_mcp`, the `mcp_ros_2_server` entrypoint and the `mcp/ros2` Docker image are unchanged.
- Documentation now lives at https://wisevision.tech/docs.

### Removed
- The optional private `extensions` import hook (the tools it loaded are now built in).
