ARG ROS_DISTRO=jazzy
# Native build: esbuild crashes under QEMU.
FROM --platform=$BUILDPLATFORM node:20-bookworm-slim AS ui_build
WORKDIR /ui
COPY server/ui/ros2_viewer_app/package*.json /ui/
RUN npm ci --no-audit --no-fund
COPY server/ui/ros2_viewer_app/build.mjs server/ui/ros2_viewer_app/tsconfig.json server/ui/ros2_viewer_app/index.template.html /ui/
COPY server/ui/ros2_viewer_app/src /ui/src
RUN npm run build

FROM ros:${ROS_DISTRO}-ros-base AS msgs_build
RUN [ "$ROS_DISTRO" != rolling ] || (apt-get -o Acquire::Retries=3 update && apt-get -o Acquire::Retries=3 upgrade -y)
ARG WISEVISION_MSGS_SHA=a6df52afd3a78a813b45923e4d7f1e04a36377ba
RUN git init -q /src/wisevision_msgs && \
    git -C /src/wisevision_msgs fetch -q --depth 1 https://github.com/wise-vision/wisevision_msgs.git "$WISEVISION_MSGS_SHA" && \
    git -C /src/wisevision_msgs checkout -q FETCH_HEAD && \
    . /opt/ros/${ROS_DISTRO}/setup.sh && \
    colcon build --base-paths /src --build-base /tmp/build \
      --install-base /root/wisevision_ws/install --merge-install \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

FROM ros:${ROS_DISTRO}-ros-base

LABEL io.modelcontextprotocol.server.name="io.github.wise-vision/ros2_mcp" \
      org.opencontainers.image.title="ROS2 MCP" \
      org.opencontainers.image.description="ROS2 MCP: open-source MCP server for ROS 2" \
      org.opencontainers.image.source="https://github.com/wise-vision/ros2_mcp" \
      org.opencontainers.image.documentation="https://wisevision.tech/docs" \
      org.opencontainers.image.licenses="MPL-2.0"

# UDPv4 avoids Fast DDS shared memory (broken without --ipc host); UV_PYTHON matches rclpy's ABI.
ENV MCP_CUSTOM_PROMPTS="false" \
    MCP_PROMPTS_LOCAL="false" \
    MCP_PROMPTS_PATH="/app/ros2_mcp_prompts" \
    MCP_PROMPTS_MODULE="extension_prompts" \
    FASTDDS_BUILTIN_TRANSPORTS="UDPv4" \
    ROS2_MCP_READONLY="false" \
    UV_PYTHON="/usr/bin/python3" \
    UV_PYTHON_DOWNLOADS="never" \
    UV_LINK_MODE="copy" \
    RMW_IMPLEMENTATION=""

COPY --from=ghcr.io/astral-sh/uv:0.9.27 /uv /uvx /usr/local/bin/

# Plain upgrade on rolling keeps back tf2_kdl, whose split fails to unpack.
RUN set -eu; \
    REQUIRED="rclpy ros2cli rmw-zenoh-cpp rmw-cyclonedds-cpp common-interfaces action-msgs \
      builtin-interfaces example-interfaces tf2-msgs unique-identifier-msgs map-msgs \
      std-msgs sensor-msgs geometry-msgs nav-msgs"; \
    OPTIONAL="nav2-msgs mavros-msgs ackermann-msgs moveit-msgs control-msgs vision-msgs \
      tf2-geometry-msgs image-transport image-transport-plugins camera-info-manager diagnostic-updater"; \
    apt-get -o Acquire::Retries=3 update; \
    [ "$ROS_DISTRO" != rolling ] || apt-get -o Acquire::Retries=3 upgrade -y; \
    pkgs=""; for p in $REQUIRED; do pkgs="$pkgs ros-$ROS_DISTRO-$p"; done; \
    mkdir -p /etc/ros2_mcp; : > /etc/ros2_mcp/skipped-packages; \
    for p in $OPTIONAL; do \
      if apt-cache show "ros-$ROS_DISTRO-$p" >/dev/null 2>&1; then pkgs="$pkgs ros-$ROS_DISTRO-$p"; \
      elif [ "$ROS_DISTRO:$p" = rolling:nav2-msgs ]; then echo "ros-$ROS_DISTRO-$p" >> /etc/ros2_mcp/skipped-packages; \
      else echo "ros-$ROS_DISTRO-$p is not released for $ROS_DISTRO" >&2; exit 1; fi; \
    done; \
    apt-get -o Acquire::Retries=3 install -y --no-install-recommends ca-certificates $pkgs; \
    rm -rf /var/lib/apt/lists/*

COPY --from=msgs_build /root/wisevision_ws/install /root/wisevision_ws/install

WORKDIR /app
# --system-site-packages exposes ROS Debian deps (e.g. empy on Lyrical+).
COPY pyproject.toml uv.lock README.md /app/
RUN uv venv --system-site-packages && uv sync --locked --extra custom-prompts --no-install-project

COPY . /app
COPY --from=ui_build /ui/index.html /app/server/ui/ros2_viewer_app/index.html
RUN uv sync --locked --extra custom-prompts && mkdir -p /ros2_mcp_prompts /app/custom_msgs

VOLUME ["/ros2_mcp_prompts"]
EXPOSE 8123
ENTRYPOINT []
CMD ["/app/scripts/run_server.sh"]
