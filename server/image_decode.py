#
#  Copyright (C) 2026 wisevision
#
#  SPDX-License-Identifier: MPL-2.0
#
#  This Source Code Form is subject to the terms of the Mozilla Public
#  License, v. 2.0. If a copy of the MPL was not distributed with this
#  file, You can obtain one at https://mozilla.org/MPL/2.0/.
#
import io

from PIL import Image as PILImage
from PIL import UnidentifiedImageError

# Restrict Pillow decoders: bytes come from untrusted topic publishers.
ACCEPTED_FORMATS = ("JPEG", "PNG")


def open_compressed_image(data) -> PILImage.Image:
    try:
        return PILImage.open(io.BytesIO(bytes(data)), formats=ACCEPTED_FORMATS)
    except UnidentifiedImageError:
        raise ValueError("not a readable JPEG or PNG image (only JPEG and PNG are accepted)") from None
