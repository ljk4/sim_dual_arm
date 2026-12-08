"""RGB8 wire codecs with unchanged camera geometry and channel order."""

from __future__ import annotations

from io import BytesIO

import numpy as np
from PIL import Image

from policy_serving.types import PolicyError


def encode_rgb(
    payload: bytes,
    width: int,
    height: int,
    encoding: str = "RAW_RGB8",
    *,
    jpeg_quality: int = 85,
) -> bytes:
    """Encode a contiguous HWC RGB capture using the selected wire format."""
    expected = width * height * 3
    if len(payload) != expected:
        raise PolicyError(
            "INVALID_OBSERVATION", f"RGB payload has {len(payload)} bytes, expected {expected}"
        )
    if encoding == "RAW_RGB8":
        return payload
    image = Image.frombytes("RGB", (width, height), payload)
    output = BytesIO()
    if encoding == "PNG_RGB8":
        image.save(output, format="PNG", compress_level=3)
    elif encoding == "JPEG_RGB8":
        image.save(output, format="JPEG", quality=jpeg_quality, subsampling=2)
    else:
        raise PolicyError("INVALID_OBSERVATION", f"unsupported image encoding: {encoding}")
    return output.getvalue()


def decode_rgb8(
    payload: bytes,
    width: int,
    height: int,
    encoding: str = "RAW_RGB8",
) -> np.ndarray:
    """Decode to CHW uint8, checking actual dimensions and RGB format."""
    if encoding == "RAW_RGB8":
        expected = width * height * 3
        if len(payload) != expected:
            raise PolicyError(
                "INVALID_OBSERVATION", f"RGB payload has {len(payload)} bytes, expected {expected}"
            )
        hwc = np.frombuffer(payload, dtype=np.uint8).reshape(height, width, 3)
    else:
        formats = {"PNG_RGB8": "PNG", "JPEG_RGB8": "JPEG"}
        if encoding not in formats:
            raise PolicyError("INVALID_OBSERVATION", f"unsupported image encoding: {encoding}")
        try:
            with Image.open(BytesIO(payload)) as image:
                if image.format != formats[encoding] or image.mode != "RGB":
                    raise PolicyError("INVALID_OBSERVATION", "image format/encoding is not RGB8")
                if image.size != (width, height):
                    raise PolicyError("INVALID_OBSERVATION", "decoded image dimensions differ")
                image.load()
                hwc = np.asarray(image, dtype=np.uint8)
        except PolicyError:
            raise
        except (OSError, ValueError) as error:
            raise PolicyError("INVALID_OBSERVATION", f"cannot decode RGB image: {error}") from error
    return hwc.transpose(2, 0, 1)


def rgb8_to_float(pixels: np.ndarray) -> np.ndarray:
    """Normalize CHW RGB8 for an existing policy adapter."""
    return pixels.astype(np.float32) / np.float32(255.0)


def decode_rgb(
    payload: bytes, width: int, height: int, encoding: str = "RAW_RGB8"
) -> np.ndarray:
    """Decode to CHW float32 in [0,1]."""
    return rgb8_to_float(decode_rgb8(payload, width, height, encoding))
