# Changelog

All notable changes to ROS2 MCP are recorded here. Releases are tagged `YYMM`.

## 2612 (2026-12-31)

### Added
- **ROS 2 Lyrical Luth** (LTS, Ubuntu 26.04, Python 3.14) is supported: CI tests, Docker images.
- **ROS 2 Rolling** is tested and published as `:rolling`, best-effort: its CI never blocks a release.
- **Release-based Docker tags** (scheme in the README, logic in `scripts/plan_images.py`):
  - `:<distro>` is the latest release, rebuilt weekly for base-image security updates;
  - `:<distro>-<YYMM>` is immutable (the workflow refuses to overwrite it);
  - `:<distro>-main` is the unreleased main branch;
  - `:latest` is the newest LTS.
  Every tag is multi-arch with `-amd64`/`-arm64` variants. `workflow_dispatch` with `release` backfills a release.
- **Publish path hardened** (`scripts/publish.sh`, shared by the workflow and a local-registry rehearsal):
  - every pushed image is the exact image that passed the smoke test (built once, then pushed);
  - publish jobs never run for pull requests;
  - release and weekly-refresh runs are serialized, so `:<distro>` can't move back to an older release;
  - backfilling an older release never moves the floating tags;
  - immutability covers the `-amd64`/`-arm64` variants and fails closed when the registry can't answer;
  - a multi-arch tag is only assembled from variants built by the same run;
  - arm64 builds natively on GitHub's arm64 runners (free for public repositories) and gets the full
    end-to-end smoke test, on pull requests too, instead of an emulated build with a type-support check;
  - one failed distro no longer blocks the other distros' multi-arch tags;
  - release tags must be on `main`, and the release commit's `server.json` image tag is checked too;
  - a new release without `.github/distros.json` is refused instead of silently treated as legacy;
  - third-party actions are pinned to commit SHAs;
  - every job has a timeout and read-only token permissions.
- **Smoke test exercises what users run**: the image `CMD` and the smoke client both start the server
  through `scripts/run_server.sh`. The client checks the server's own read-only allowlist and its release
  version. It uses a topic and payload unique to the run, so another publisher on the network can't make
  it pass.
- CI pins `uv` to the image's version (0.9.27) and asserts numpy comes from the locked venv.
- **Same-month releases**: `YYMM.N` (e.g. `2610.1`) is a release tag too, ordered numerically. The Docker workflow
  refuses to publish a release whose `server.json` doesn't carry that version.
- **End-to-end smoke test** (`scripts/smoke_e2e.sh`): a real publisher plus the server over stdio, for Fast DDS,
  Cyclone DDS and Zenoh. Runs on every PR and gates every image push.
- `.github/distros.json` is the one list of shipped distros. CI matrices read it, and a test keeps the README
  support grid in sync with it.

### Changed
- `:<distro>` now follows the latest release instead of `main` (use `:<distro>-main` for unreleased code).
  `server.json` points at the immutable `:jazzy-<version>` image.
- Images build from the official `ros:<distro>-ros-base` and compile `wisevision_msgs` themselves (no prebuilt base
  image), so every distro builds and picks up current base-image updates.
- **Image builds and `apt-get install` steps in CI survive an apt mirror that is mid-sync.** An Ubuntu mirror
  can serve an index that names packages it does not serve yet (`404  Not Found`, `File has unexpected size`,
  `Hash Sum mismatch`) for 5 to 21 minutes, which failed `Build + smoke` four times in one day. The new
  `scripts/retry_on_mirror_sync.sh` runs the build (or the install) up to 4 times, waiting 5, 10 and 10 minutes
  between attempts, and retries only when the output of that attempt shows one of those apt lines. Any other failure still
  fails at once. The Dockerfile's apt steps also use `-o Acquire::Retries=3` for short network blips.

### Fixed
- The SSE transport (`--transport sse`) now checks `Host` and `Origin` like Streamable HTTP does: a loopback bind
  accepts localhost only, `--allowed-host` / `ROS2_MCP_ALLOWED_HOSTS` apply to it, and other hosts get 421/403.
  Before, it checked neither, so a web page open on the operator's machine could reach a loopback SSE server
  (DNS rebinding) and call its tools. It also no longer runs in Starlette debug mode, which sent Python tracebacks
  to HTTP callers, no longer logs an exception each time an SSE client disconnects, and prints the same
  no-authentication warning as Streamable HTTP on a non-loopback bind.
- The ROS 2 Viewer App escapes `<`, `>` and `&` in the config it writes into its inline script, so a topic name
  or plot field containing `</script>` can no longer end that script and inject markup into the viewer. The last
  viewer config is now kept per MCP session: over Streamable HTTP or SSE, one client no longer receives the config
  another client set when it opens `ui://ros2-viewer/app` or calls `ros2_viewer_config`.
- `ros2_topic_subscribe` and `ros2_subscribe_multiple_topics` now give a new subscription time to connect to
  publishers before its receive window starts, and report the discovery wait and publisher count (#71; builds on
  #89 by @onlyslime). A publisher that appears after the call starts is matched with its own QoS (best effort,
  latched). On Humble, the window no longer ends before the subscription had a chance to connect. Topics
  subscribed together wait in parallel. `MCP_ROS_SUBSCRIBE_DISCOVERY_SEC` (default 5, `0` = no wait) limits the
  wait.
- `ros2_topic_publish` no longer creates a ROS node for every publish (a stop message included). It created
  and destroyed a temporary node only to read the QoS of the topic's subscribers, blocking the event loop while
  it did. It now asks the server's own node, with the same answer (400 of 400 comparisons). Measured on a loaded
  development host (Jazzy, Fast DDS, subscriber in another process, 200 repeats, two runs): the temporary node took
  12.2 ms at best, 24.6 to 30.6 ms median and 58.4 ms at worst; the server's own node took 0.2 ms at best,
  0.3 to 0.4 ms median and 1.3 ms at worst.
- The locked-environment check (`scripts/check_locked_env.py`) no longer fails every ROS 2 Rolling job. It reported
  `colorama`, which `uv.lock` lists only for Windows and which Rolling's base image ships as `python3-colorama`. A
  locked package that resolves from outside the venv is now reported only when this environment needs it: a
  distribution in the venv requires it (markers and asked-for extras applied), or the venv has its own copy and
  another copy shadows it. The check needs `packaging` (present in the ROS images) and fails with exit code 2
  when it cannot import it, instead of skipping.
- Same-host robots: topics were discovered but no messages arrived (Fast DDS shared memory can't cross the
  container's IPC namespace). Images now set `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. `RMW_FASTRTPS_USE_SHM` had no effect
  and is removed.
- A timed `ros2_topic_publish` (`frequency` + `duration`) no longer blocks the server: other tool calls are
  served while it runs (#77).
  - A newer publish on the same topic, or `cancel_active_publish`, stops it, and the stop message is the last
    one on the topic. This works under any name of the topic (relative or absolute, with a namespace or remap).
  - The stopped call now gets a normal answer with `status: "stopped"` and `stopped_by` (`newer_publish` or
    `cancel_active_publish`) instead of no answer at all.
  - `duration` is capped at 300 seconds and `frequency` at 1000 Hz, for `ros2_topic_publish` and
    `ros2_publish_multiple_topics`.
- A timed publish (`frequency` + `duration`) could publish far faster than asked, for example 80 messages instead of 30
  for 100 Hz over 0.3 s, when the server ran on the uvloop event loop (used automatically when uvloop is installed;
  its timers can wake up to 1 ms early). The burst is gone. Whatever the event loop does, a timed publish sends at most
  `floor(duration x frequency) + 1` messages, and two messages are never closer than one interval minus a tolerance of
  at most 1 ms (and at most half an interval, so 0.5 ms at the 1000 Hz cap). A late wake is never made up for with a
  burst, so a loaded server can publish slower than asked, never faster.
- A single `ros2_topic_publish` could be lost although the tool answered `published`: its publisher was removed
  right after publishing, before reliable subscribers had acknowledged the message (a "stop" sent as the first
  publish after a fresh server start was lost in 2 of 40 starts). It now waits, without blocking the server and
  for at most 5 seconds, until reliable subscribers acknowledged the message, and only then removes the publisher.
  The result gains `acknowledged`; `false` comes with a `warning` and means some reliable subscriber had not
  acknowledged in time (the status stays `published`).
- In containers, the first tool call of a fresh server waits at least 3.5 seconds for ROS 2 discovery (it took 1.1 to
  4.1 before; `MCP_ROS_DISCOVERY_DELAY_SEC` changes it). With a shorter wait the server sometimes knew only part of
  the robot, and a first publish did not reach every subscriber.
- `ros2_topic_publish` reports `subscribers`, how many were connected when a single message went out. `0` means nobody
  received it.
- A single `ros2_topic_publish` to a best-effort subscriber takes 0.2 seconds longer, so that the message is not lost
  while the publisher connects or goes away. The reply says when a subscriber cannot confirm a message.
- A stop or `cancel_active_publish` that arrives right behind `ros2_publish_multiple_topics` is no longer missed.
  Cancelling that request stops all its topics at once.
- `ros2_service_call` accepts remapped and relative service names, and checks the service it will really call.
- The discovery wait of the first call no longer blocks other clients when that call is a publish.
- `ros2_action_subscribe_feedback` and `ros2_action_subscribe_status` refuse a negative duration.
- The Docker images no longer contain `python3-pip`, `build-essential`, `python3-colcon-common-extensions` and
  `action-tutorials-interfaces`. Images built on top of ours have to install what they need.
- For Python callers: `publish_to_topic` and `publish_multiple_topics` are coroutines now.
- Dependencies with known vulnerabilities are updated: `mcp` 1.30.0 (now the minimum), `certifi` 2026.11.20, and Pillow
  13.0.0 on Python 3.11 and later. Humble (Python 3.10) stays on Pillow 12.3.0: Pillow 13 does not support it.
- `sensor_msgs/CompressedImage` data is decoded only as JPEG or PNG. Before, whoever published on a topic could make
  the server run any image decoder Pillow has. Other formats (`compressed_image_transport`'s `tiff` included) now
  return an error that names the accepted formats.
- `ros2_get_messages_stored_in_influx_data_base` is listed only where the `lora_msgs` package (WiseVision Data Black
  Box) is installed; before, it answered `No module named 'lora_msgs'`. Calling it without the package now says what
  is missing. The Docker images contain the package and keep the tool (#70).
- `ros2_cancel_action_goal` with a goal id failed on every call (`'ROS2Manager' object has no attribute
  '_hex_to_uuid_bytes'`).
- `ros2_send_action_goal` answered `"goal_id": null` for accepted goals, so they could not be cancelled.
- `ros2_service_call` no longer waits forever for a reply. It gives up after 30 seconds, or after the new optional
  `timeout_sec`, with an error that says the server may still carry the request out.
- `ros2_send_action_goal` no longer waits forever for an action server that does not answer the goal request. After
  10 seconds it returns an error with the `goal_id`: the goal may still be accepted, and can be cancelled with that id.
- `ros2_service_call` with an unknown service or service type returns a proper MCP error message.
- `ros2_action_subscribe_status` reports its own error instead of failing on an unbound variable, and it and
  `ros2_action_subscribe_feedback` no longer leave a temporary ROS node behind on every call.
- Choosing QoS for one topic no longer changes the default QoS profile that later publishers and subscriptions start
  from.
- Service and action calls no longer share the server's node: each one brings its own and removes it afterwards. A
  publisher removed while another call was waiting could fail that call with `InvalidHandle` and could leave every
  later service and action call timing out. A hung service call no longer delays a cancel or any other call.
- `ros2_action_request_result` failed on every real action (`type object ... has no attribute 'GetResult'`).
- `ros2_send_action_goal` keeps the `goal_id` in every error that happens after the goal was sent, and says the goal
  may be running. With `wait_for_result` it also tries to cancel the goal, and the answer says in `cancel_confirmed`
  whether the action server accepted that.
- `ros2_cancel_action_goal` that gets no answer in time says the cancel is not confirmed and may still take effect.
- Cancelling a goal, reading its result, feedback and status now follow action remappings (`-r /name:=/other`), as
  sending a goal does. Before, a cancel under the remapped name did not reach the robot. On Humble, where
  action clients ignore remappings, all action tools now apply them.
- The action tools refuse a timeout that is not a positive finite number before anything is sent. A negative one
  waited forever.
- Action calls no longer leave an action client behind on every call.
- The viewer-only tools now reach the client with their `ui_only` mark in `_meta`.
- The ROS 2 Viewer App no longer leaves stream sessions running on the server:
  - a double click on **Start**, or auto-start plus a click, creates one session instead of two;
  - the live session is stopped when the viewer is closed or its page is left. This is best-effort: a host that
    removes the app's frame at once may not pass the request on.
- The ROS 2 Viewer App collects plot fields from the streamed messages (they were all discarded). Switching the
  view, also while a stream is starting, restarts the stream with a topic of the new view, or stops it if there
  is none. A view you chose is no longer overridden by the configured topic or kind.
- In the ROS 2 Viewer App, **Stop** also works while a stream is starting or restarting, and nothing starts again
  behind it. A stop that fails is tried once more; if that fails too, the viewer shows the error and is stopped.
- The ROS 2 Viewer App accepts tool replies only from its host window, no longer from any window that posts one.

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
