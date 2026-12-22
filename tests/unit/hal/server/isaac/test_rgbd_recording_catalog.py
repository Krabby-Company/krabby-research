"""Unit tests for Isaac Sim HAL rgbd recording catalog."""

from __future__ import annotations

from hal.server.isaac.rgbd_recording_catalog import isaac_hal_teleop_bootstrap_catalog_ids


def test_isaac_teleop_bootstrap_includes_gray16_depth_rows() -> None:
    bootstrap = isaac_hal_teleop_bootstrap_catalog_ids()
    assert bootstrap == (
        "front_rgbd",
        "front_rgbd_gray16_depth",
        "belly_right_tof_gray16_depth",
        "belly_left_tof_gray16_depth",
        "rear_tof_gray16_depth",
    )
