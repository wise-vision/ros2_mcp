#
#  Copyright (C) 2026 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
import base64
import io

import numpy as np
from PIL import Image as PILImage
from PIL import UnidentifiedImageError

# Restrict Pillow decoders: bytes come from untrusted topic publishers.
ACCEPTED_FORMATS = ("JPEG", "PNG")
IMAGE_MSG_TYPES = ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage")


def open_compressed_image(data) -> PILImage.Image:
    try:
        return PILImage.open(io.BytesIO(bytes(data)), formats=ACCEPTED_FORMATS)
    except UnidentifiedImageError:
        raise ValueError("not a readable JPEG or PNG image (only JPEG and PNG are accepted)") from None


def decode_image_messages(msg_type: str, messages) -> list[dict]:
    images = []
    for ros_msg in messages:
        if msg_type == "sensor_msgs/msg/Image":
            if ros_msg.encoding not in ("rgb8", "bgr8", "rgba8"):
                images.append({"error": f"Unsupported encoding: {ros_msg.encoding}"})
                continue
            err_label = "image"
        else:
            err_label = "compressed image"
        try:
            if msg_type == "sensor_msgs/msg/Image":
                channels = 4 if ros_msg.encoding == "rgba8" else 3
                img_array = np.frombuffer(ros_msg.data, dtype=np.uint8).reshape(
                    (ros_msg.height, ros_msg.width, channels)
                )
                if ros_msg.encoding == "bgr8":
                    img_array = img_array[..., ::-1]
                pil_img = PILImage.fromarray(img_array, mode="RGBA" if channels == 4 else "RGB")
            else:
                pil_img = open_compressed_image(ros_msg.data)
                if pil_img.mode not in ("RGB", "RGBA"):
                    pil_img = pil_img.convert("RGB")
            buffer = io.BytesIO()
            pil_img.save(buffer, format="PNG")
            images.append(
                {
                    "type": "image",
                    "data": base64.b64encode(buffer.getvalue()).decode("utf-8"),
                    "mimeType": "image/png",
                }
            )
        except Exception as e:
            images.append({"error": f"Failed to process {err_label}: {str(e)}"})
    return images
