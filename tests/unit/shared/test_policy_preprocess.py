"""Inference masks preserve decoded camera identity and original RGB8 data."""

import numpy as np

from policy_serving.config import CameraMask
from policy_serving.preprocess import mask_rgb8_cameras


def test_zero_and_mean_masks_preserve_rgb8_shape_order_and_original_frames():
    frame = np.array(
        [[[10, 20, 30], [11, 23, 35]], [[12, 22, 40], [13, 26, 43]]], dtype=np.uint8
    ).transpose(2, 0, 1)
    original = frame.copy()
    frame.setflags(write=False)
    images = {"zero": frame, "untouched": frame, "mean": frame}
    masks = (
        CameraMask(camera_name="mean", mode="mean"), CameraMask(camera_name="zero", mode="zero")
    )

    output = mask_rgb8_cameras(images, observation_id=7, settings=masks)

    assert tuple(output) == tuple(images)
    assert output["untouched"] is images["untouched"]
    assert all(
        pixels.shape == frame.shape and pixels.dtype == np.uint8 for pixels in output.values()
    )
    np.testing.assert_array_equal(output["zero"], np.zeros_like(frame))
    expected_mean = np.broadcast_to(np.array([12, 23, 37])[:, None, None], frame.shape)
    np.testing.assert_array_equal(output["mean"], expected_mean)
    assert not any(np.shares_memory(output[camera], frame) for camera in ("zero", "mean"))
    np.testing.assert_array_equal(frame, original)


def test_noise_is_per_observation_camera_and_seed_without_touching_global_rng():
    images = dict.fromkeys(("left", "right"), np.zeros((3, 5, 9), dtype=np.uint8))
    left = CameraMask(camera_name="left", mode="noise", seed=0)
    right = CameraMask(camera_name="right", mode="noise", seed=0)
    before = np.random.get_state()

    first = mask_rgb8_cameras(images, observation_id=7, settings=(left, right))
    later = mask_rgb8_cameras(images, observation_id=8, settings=(left,))
    replay = mask_rgb8_cameras(images, observation_id=7, settings=(right, left))
    alternate = mask_rgb8_cameras(
        images, observation_id=7, settings=(CameraMask(camera_name="left", mode="noise", seed=1),)
    )

    for camera in images:
        np.testing.assert_array_equal(first[camera], replay[camera])
        assert first[camera].shape == images[camera].shape
        assert first[camera].dtype == np.uint8
        assert not np.any(images[camera])
    assert not np.array_equal(first["left"], first["right"])
    assert not np.array_equal(first["left"], later["left"])
    assert not np.array_equal(first["left"], alternate["left"])
    after = np.random.get_state()
    assert before[0] == after[0] and before[2:] == after[2:]
    np.testing.assert_array_equal(before[1], after[1])


def test_no_masks_passes_through_without_a_copy():
    images = {"camera": np.zeros((3, 2, 2), dtype=np.uint8)}
    assert mask_rgb8_cameras(images, observation_id=1, settings=()) is images
