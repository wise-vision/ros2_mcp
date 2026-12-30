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
"""CompressedImage data is decoded as JPEG or PNG only, on all three paths that open it.

The bytes come from whoever publishes on the topic. Without a format list Pillow picks the decoder
from the bytes, so a publisher could reach any of its decoders (TIFF, PSD, FPX, ...).
"""

import base64
import io
from unittest.mock import MagicMock, patch

import pytest
from PIL import Image as PILImage
from sensor_msgs.msg import CompressedImage

import server.ros2_manager as rm
import server.ros2_manager_extended as ext

TOPIC = "/camera/compressed"
TYPE = "sensor_msgs/msg/CompressedImage"


def _msg(image_format: str, label: str) -> CompressedImage:
    buffer = io.BytesIO()
    PILImage.new("RGB", (4, 3), (200, 10, 10)).save(buffer, format=image_format)
    msg = CompressedImage()
    msg.format = label
    msg.data = buffer.getvalue()
    return msg


def _viewer_stream(msg) -> dict:
    return rm.ROS2Manager._encode_image_msg_to_jpeg_b64(
        MagicMock(), msg, TYPE, max_width=None, max_height=None, jpeg_quality=80
    )


def _node_delivering(msg):
    """A stand-in node and executor: the first spin hands ``msg`` to the subscription's callback."""
    node, executor, callbacks = MagicMock(), MagicMock(), []
    node.get_topic_names_and_types.return_value = [(TOPIC, [TYPE])]
    node.create_subscription.side_effect = lambda cls, name, callback, qos: callbacks.append(callback)

    def spin_once(timeout_sec=None):
        while callbacks:
            callbacks.pop()(msg)

    executor.spin_once.side_effect = spin_once
    return node, executor


def _subscribe_topic(msg) -> dict:
    node, executor = _node_delivering(msg)
    manager = MagicMock()
    manager.node = node
    with patch.object(rm, "Node", return_value=node), patch.object(
        rm, "SingleThreadedExecutor", return_value=executor
    ), patch.object(rm.rclpy, "ok", return_value=True):
        result = rm.ROS2Manager.subscribe_topic(manager, TOPIC, duration=5.0, message_limit=1)
    (image,) = result["messages"]
    return image


def _subscribe_multiple_topics(msg) -> dict:
    node, executor = _node_delivering(msg)
    manager = ext.ExtendedROS2Manager(base_manager=MagicMock())
    with patch.object(ext, "Node", return_value=node), patch.object(
        ext, "SingleThreadedExecutor", return_value=executor
    ), patch.object(ext.rclpy, "ok", return_value=True):
        result = manager.subscribe_multiple_topics([{"name": TOPIC, "duration": 5.0, "message_limit": 1}])
    (image,) = result[TOPIC]["messages"]
    return image


PATHS = [_viewer_stream, _subscribe_topic, _subscribe_multiple_topics]


@pytest.mark.parametrize("path", PATHS)
@pytest.mark.parametrize("image_format,label", [("JPEG", "jpeg"), ("PNG", "png"), ("JPEG", ""), ("PNG", "")])
def test_jpeg_and_png_are_decoded(path, image_format, label):
    image = path(_msg(image_format, label))
    assert "error" not in image
    decoded = PILImage.open(io.BytesIO(base64.b64decode(image["data"])))
    assert decoded.size == (4, 3)
    assert image["mimeType"] == f"image/{decoded.format.lower()}"


@pytest.mark.parametrize("path", PATHS)
@pytest.mark.parametrize(
    "image_format,label",
    # The last one: a label that claims JPEG must not get other bytes through.
    [("TIFF", "tiff"), ("BMP", "bmp"), ("TIFF", "jpeg")],
)
def test_other_formats_are_refused_and_the_accepted_ones_named(path, image_format, label):
    image = path(_msg(image_format, label))
    assert "data" not in image
    assert "JPEG" in image["error"] and "PNG" in image["error"]


@pytest.mark.parametrize("path", PATHS)
def test_an_empty_frame_labelled_jpeg_is_an_error(path):
    msg = _msg("JPEG", "jpeg")
    msg.data = b""
    image = path(msg)
    assert "data" not in image and "JPEG" in image["error"]
