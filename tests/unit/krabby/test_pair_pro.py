"""Tests for krabby pair-pro packaging."""
from __future__ import annotations

from importlib import resources
from pathlib import Path


def test_pair_pro_script_is_package_data():
    ref = resources.files("krabby").joinpath("scripts/pair_pro_controller.sh")
    with resources.as_file(ref) as path:
        assert Path(path).is_file()
        text = Path(path).read_text(encoding="utf-8")
        assert "bluetoothctl" in text
