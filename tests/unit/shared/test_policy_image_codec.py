"""RGB wire formats preserve geometry, channel order and explicit failure semantics."""

from io import BytesIO

import numpy as np
import pytest
from PIL import Image
from policy_serving.images import decode_rgb, encode_rgb
from policy_serving.types import PolicyError


def _pixels():
    rows, columns = np.indices((48, 64))
    return np.stack((160 + columns, 40 + rows, 10 + columns // 2 + rows // 4), axis=-1).astype(
        np.uint8
    )


@pytest.mark.parametrize("encoding", ["RAW_RGB8", "PNG_RGB8"])
def test_lossless_rgb_wire_formats_preserve_every_pixel(encoding):
    pixels = _pixels()
    payload = encode_rgb(pixels.tobytes(), 64, 48, encoding)
    decoded = decode_rgb(payload, 64, 48, encoding)
    assert decoded.shape == (3, 48, 64)
    assert decoded.dtype == np.float32
    np.testing.assert_array_equal(
        np.rint(decoded * 255).astype(np.uint8), pixels.transpose(2, 0, 1)
    )
    if encoding == "RAW_RGB8":
        assert payload == pixels.tobytes()
    else:
        assert payload.startswith(b"\x89PNG\r\n\x1a\n")


def test_jpeg_preserves_rgb_channel_order_with_bounded_quantization_error():
    pixels = _pixels()
    payload = encode_rgb(pixels.tobytes(), 64, 48, "JPEG_RGB8", jpeg_quality=90)
    decoded = decode_rgb(payload, 64, 48, "JPEG_RGB8")
    error = np.abs(decoded * 255 - pixels.transpose(2, 0, 1).astype(np.float32))
    assert error.mean() < 3.0
    assert error.max() < 12
    assert decoded[0].mean() > decoded[1].mean() > decoded[2].mean()
    assert payload.startswith(b"\xff\xd8")
    assert len(payload) < pixels.nbytes


@pytest.mark.parametrize("encoding", ["PNG_RGB8", "JPEG_RGB8"])
@pytest.mark.parametrize("fault", ["damaged", "dimensions", "format", "grayscale"])
def test_compressed_payload_faults_are_rejected(encoding, fault):
    pixels = _pixels()
    payload = encode_rgb(pixels.tobytes(), 64, 48, encoding)
    width = 64
    if fault == "damaged":
        payload = b"damaged image"
    elif fault == "dimensions":
        width += 1
    elif fault == "format":
        other = "JPEG_RGB8" if encoding == "PNG_RGB8" else "PNG_RGB8"
        payload = encode_rgb(pixels.tobytes(), 64, 48, other)
    else:
        stream = BytesIO()
        Image.fromarray(pixels[:, :, 0]).save(
            stream, format="PNG" if encoding == "PNG_RGB8" else "JPEG"
        )
        payload = stream.getvalue()
    with pytest.raises(PolicyError, match="INVALID_OBSERVATION"):
        decode_rgb(payload, width, 48, encoding)


def test_unknown_encoding_and_incomplete_raw_captures_are_rejected():
    pixels = _pixels()
    for operation in (encode_rgb, decode_rgb):
        with pytest.raises(PolicyError, match="unsupported image encoding"):
            operation(pixels.tobytes(), 64, 48, "WEBP_RGB8")
        with pytest.raises(PolicyError, match="RGB payload"):
            operation(pixels.tobytes()[:-1], 64, 48, "RAW_RGB8")
