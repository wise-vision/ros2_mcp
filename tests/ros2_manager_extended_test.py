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

import asyncio
import base64
import io

import numpy as np
import pytest
from nav_msgs.msg import OccupancyGrid
from PIL import Image as PILImage
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from ros_helpers import wait_for
from sensor_msgs.msg import Image, Imu, PointCloud2, PointField

from server.ros2_manager_extended import ExtendedROS2Manager

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def _imu(x: float) -> Imu:
    msg = Imu()
    msg.linear_acceleration.x = x
    return msg


def _red_image() -> Image:
    height, width = 480, 640
    red = np.zeros((height, width, 3), dtype=np.uint8)
    red[:, :] = [0, 0, 255]
    msg = Image(height=height, width=width, encoding="bgr8", step=width * 3, data=red.tobytes())
    msg.header.frame_id = "camera_frame"
    return msg


def _pointcloud(points) -> PointCloud2:
    msg = PointCloud2(
        height=1,
        width=len(points),
        fields=[
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ],
        is_bigendian=False,
        point_step=16,
        row_step=16 * len(points),
        is_dense=True,
        data=np.array(points, dtype=np.float32).tobytes(),
    )
    msg.header.frame_id = "map"
    return msg


def _publish(peer, manager, topic: str, msg_type, msg, qos=10, period: float = 0.1) -> None:
    pub = peer.node.create_publisher(msg_type, topic, qos)
    pub.publish(msg)
    peer.node.create_timer(period, lambda: pub.publish(msg))
    wait_for(lambda: manager.node.count_publishers(topic) > 0, f"{topic} publisher visible")


def _decode_png(image_content):
    assert image_content.type == "image" and image_content.mimeType == "image/png"
    raw = base64.b64decode(image_content.data)
    assert raw.startswith(b"\x89PNG\r\n\x1a\n")
    return PILImage.open(io.BytesIO(raw))


def test_subscribe_multiple_topics(manager, peer):
    _publish(peer, manager, "/topic_1", Imu, _imu(1.0))
    _publish(peer, manager, "/topic_2", Imu, _imu(2.0))
    result = ExtendedROS2Manager(manager).subscribe_multiple_topics(
        [{"name": "/topic_1", "message_limit": 1}, {"name": "/topic_2", "message_limit": 1}]
    )
    assert result["/topic_1"]["count"] == 1
    assert result["/topic_1"]["messages"][0]["_linear_acceleration"]["_x"] == pytest.approx(1.0, abs=1e-3)
    assert result["/topic_2"]["count"] == 1
    assert result["/topic_2"]["messages"][0]["_linear_acceleration"]["_x"] == pytest.approx(2.0, abs=1e-3)


def test_subscribe_multiple_topics_with_one_no_exist(manager, peer):
    _publish(peer, manager, "/topic_1", Imu, _imu(1.0))
    result = ExtendedROS2Manager(manager).subscribe_multiple_topics(
        [{"name": "/topic_1", "message_limit": 1}, {"name": "/topic_2", "message_limit": 1}]
    )
    assert result["/topic_1"]["count"] == 1
    assert result["/topic_1"]["messages"][0]["_linear_acceleration"]["_x"] == pytest.approx(1.0, abs=1e-3)
    assert result["/topic_2"]["error"] == "Topic not found or has no types"


def test_subscribe_multiple_topics_with_image_message(manager, peer):
    img_msg = _red_image()
    _publish(peer, manager, "/topic_1", Image, img_msg)
    _publish(peer, manager, "/topic_2", Image, img_msg)
    result = ExtendedROS2Manager(manager).subscribe_multiple_topics(
        [{"name": "/topic_1", "message_limit": 1}, {"name": "/topic_2", "message_limit": 1}]
    )
    for topic in ("/topic_1", "/topic_2"):
        assert result[topic]["count"] == 1
        msg = result[topic]["messages"][0]
        assert msg["type"] == "image" and msg["mimeType"] == "image/png"
        assert base64.b64decode(msg["data"]).startswith(b"\x89PNG\r\n\x1a\n")


@pytest.mark.parametrize(
    "configs, key, fragment",
    [
        ([{"name": ""}, {"name": None}], "<invalid_or_empty>", "empty"),
        ([{}, {"name": ""}], "<invalid_or_empty>", "topic name"),
        ([{"name": "/nonexistent_topic", "message_limit": 1}], "/nonexistent_topic", "not found"),
    ],
)
def test_subscribe_multiple_topics_invalid_configs(manager, configs, key, fragment):
    result = ExtendedROS2Manager(manager).subscribe_multiple_topics(configs)
    assert fragment in result[key]["error"].lower()


def test_publish_multiple_topics(manager, peer):
    topic_1, topic_2 = "/test_topic_publisher_1", "/test_topic_publisher_2"
    msgs1, msgs2 = [], []
    peer.node.create_subscription(Imu, topic_1, msgs1.append, 10)
    peer.node.create_subscription(Imu, topic_2, msgs2.append, 10)

    configs = [
        {"topic_name": topic_1, "message_type": "sensor_msgs/msg/Imu", "data": {"linear_acceleration": {"x": 1.0}}, "frequency": 200, "duration": 1},
        {"topic_name": topic_2, "message_type": "sensor_msgs/msg/Imu", "data": {"linear_acceleration": {"x": 2.0}}, "frequency": 200, "duration": 1},
    ]
    result = asyncio.run(ExtendedROS2Manager(manager).publish_multiple_topics(configs))

    assert result == {topic_1: "Publishing started", topic_2: "Publishing started"}
    wait_for(lambda: msgs1 and msgs2, "messages received on both topics")
    assert msgs1[0].linear_acceleration.x == pytest.approx(1.0, abs=1e-3)
    assert msgs2[0].linear_acceleration.x == pytest.approx(2.0, abs=1e-3)


@pytest.mark.parametrize(
    "configs, expected_key, fragment",
    [
        (
            [{"topic_name": "/invalid_type_topic", "message_type": "sensor_msgs/msg/NonExistent", "data": {"linear_acceleration": {"x": 1.0}}, "frequency": 10, "duration": 1.0}],
            "/invalid_type_topic",
            "Invalid message type",
        ),
        (
            [{"topic_name": "/invalid_data_topic", "message_type": "sensor_msgs/msg/Imu", "data": {"linear_acceleration": {"x": "not_a_number"}}, "frequency": 10, "duration": 1.0}],
            "/invalid_data_topic",
            "Failed to publish",
        ),
        (
            [
                {"message_type": "sensor_msgs/msg/Imu", "data": {"linear_acceleration": {"x": 1.0}}},
                {"topic_name": "/missing_data", "message_type": "sensor_msgs/msg/Imu"},
                {"topic_name": "/missing_type", "data": {"linear_acceleration": {"x": 1.0}}},
            ],
            "<unknown>",
            "Invalid config",
        ),
    ],
)
def test_publish_multiple_topics_errors(manager, configs, expected_key, fragment):
    result = asyncio.run(ExtendedROS2Manager(manager).publish_multiple_topics(configs))
    assert expected_key in result
    assert all(fragment in status for status in result.values())


def test_get_single_map_from_topic_renders_occupancy_grid(manager, peer):
    grid = OccupancyGrid(data=[-1, 0, 100, 0, 0, 100])
    grid.info.width, grid.info.height, grid.info.resolution = 3, 2, 0.05
    _publish(peer, manager, "/test_map", OccupancyGrid, grid, qos=LATCHED)

    img = _decode_png(ExtendedROS2Manager(manager).get_single_map_from_topic("/test_map", timeout=5.0))
    assert img.mode == "L" and img.size == (3, 2)
    assert list(img.getdata()) == [255, 255, 0, 205, 255, 0]  # flipped vertically: row 1 then row 0


def test_get_single_map_from_topic_missing_topic_raises(manager):
    with pytest.raises(ValueError, match="not found"):
        ExtendedROS2Manager(manager).get_single_map_from_topic("/no_such_map", timeout=0.5)


def test_get_single_bev_from_pointcloud_renders_png(manager, peer):
    pts = [[x * 0.1, y * 0.1, 0.5, float(x + y)] for x in range(20) for y in range(20)]
    _publish(peer, manager, "/test_points", PointCloud2, _pointcloud(pts), qos=LATCHED)

    img = _decode_png(
        ExtendedROS2Manager(manager).get_single_bev_from_pointcloud(
            "/test_points", timeout=5.0, resolution=0.1, max_pixels=64
        )
    )
    assert img.mode == "RGB"
    w, h = img.size
    assert 1 <= w <= 64 and 1 <= h <= 64
    assert any(p != (0, 0, 0) for p in img.getdata())


def test_get_single_bev_from_pointcloud_z_filter_empty_returns_blank(manager, peer):
    pts = [[0.0, 0.0, 0.5, 1.0], [1.0, 1.0, 0.5, 2.0]]
    _publish(peer, manager, "/test_points_z", PointCloud2, _pointcloud(pts), qos=LATCHED)

    img = _decode_png(
        ExtendedROS2Manager(manager).get_single_bev_from_pointcloud("/test_points_z", timeout=5.0, z_filter=(5.0, 6.0))
    )
    assert img.size == (256, 256) and set(img.getdata()) == {(0, 0, 0)}


def test_get_single_bev_rejects_non_positive_max_pixels(manager):
    with pytest.raises(ValueError, match="max_pixels"):
        ExtendedROS2Manager(manager).get_single_bev_from_pointcloud("/whatever", max_pixels=0)


def test_publish_multiple_topics_takes_the_default_for_a_frequency_of_none(manager):
    config = {
        "topic_name": "/defaults",
        "message_type": "std_msgs/msg/String",
        "data": {"data": "x"},
        "frequency": None,
        "duration": 0.1,
    }
    result = asyncio.run(asyncio.wait_for(ExtendedROS2Manager(manager).publish_multiple_topics([config]), 5.0))
    assert result == {"/defaults": "Publishing started"}
