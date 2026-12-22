"""Client wiring: HAL --stm must match mapper stm=True on command publishers."""

from __future__ import annotations

from unittest.mock import MagicMock, patch

import numpy as np

from compute.parkour.inference_client import ParkourInferenceClient
from controller.control_loop import ControlLoop, ControlLoopConfig, ControlMode
from hal.client.config import HalClientConfig
from hal.server.robot_definition_krabby_hex import KRABBY_HEX_DEFINITION


class TestCliUnoStmFlag:
    def test_krabby_uno_help_lists_stm(self):
        import subprocess
        import sys
        from pathlib import Path

        root = Path(__file__).resolve().parents[2]
        proc = subprocess.run(
            [sys.executable, "-m", "controller.cli.cli_uno", "--help"],
            cwd=root,
            capture_output=True,
            text=True,
            check=True,
        )
        assert "--stm" in proc.stdout


@patch("controller.control_loop.GamepadToIsaacSimHALMapper")
@patch("controller.control_loop.GamepadToKrabbyHALMapper")
@patch("controller.control_loop.HalClient")
@patch("controller.control_loop.InputController")
class TestControlLoopStmWiring:
    def test_isaacsim_mode_stm_uses_krabby_duty_mapper(
        self,
        mock_input_cls: MagicMock,
        mock_hal_cls: MagicMock,
        mock_krabby_mapper_cls: MagicMock,
        mock_isaac_mapper_cls: MagicMock,
    ):
        mock_input = MagicMock()
        mock_input_cls.get_instance.return_value = mock_input

        config = ControlLoopConfig(
            mode=ControlMode.INPUT_CONTROLLER_ISAACSIM,
            hal_client_config=HalClientConfig(
                observation_endpoint="tcp://127.0.0.1:5555",
                command_endpoint="tcp://127.0.0.1:5556",
            ),
            isaacsim_robot_definition=KRABBY_HEX_DEFINITION,
            stm=True,
        )
        loop = ControlLoop(config)
        loop.start()
        try:
            mock_krabby_mapper_cls.assert_called_once()
            _, kwargs = mock_krabby_mapper_cls.call_args
            assert kwargs["stm"] is True
            mock_isaac_mapper_cls.assert_not_called()
        finally:
            loop.stop()
    def test_krabby_mode_passes_stm_to_mapper(
        self,
        mock_input_cls: MagicMock,
        mock_hal_cls: MagicMock,
        mock_krabby_mapper_cls: MagicMock,
        mock_isaac_mapper_cls: MagicMock,
    ):
        mock_input = MagicMock()
        mock_input_cls.get_instance.return_value = mock_input

        config = ControlLoopConfig(
            mode=ControlMode.INPUT_CONTROLLER_KRABBY,
            hal_client_config=HalClientConfig(
                observation_endpoint="tcp://127.0.0.1:6001",
                command_endpoint="tcp://127.0.0.1:6002",
            ),
            krabby_gamepad_robot_definition=KRABBY_HEX_DEFINITION,
            stm=True,
        )
        loop = ControlLoop(config)
        loop.start()
        try:
            _, kwargs = mock_krabby_mapper_cls.call_args
            assert kwargs["stm"] is True
        finally:
            loop.stop()

    def test_webrtc_mode_passes_stm_to_mapper(
        self,
        mock_input_cls: MagicMock,
        mock_hal_cls: MagicMock,
        mock_krabby_mapper_cls: MagicMock,
        mock_isaac_mapper_cls: MagicMock,
    ):
        from teleop.edge.webrtc_input_controller import WebRTCInputController

        config = ControlLoopConfig(
            mode=ControlMode.INPUT_CONTROLLER_WEBRTC,
            webrtc_input_controller=WebRTCInputController(),
            hal_client_config=HalClientConfig(
                observation_endpoint="tcp://127.0.0.1:6001",
                command_endpoint="tcp://127.0.0.1:6002",
            ),
            krabby_gamepad_robot_definition=KRABBY_HEX_DEFINITION,
            stm=True,
        )
        loop = ControlLoop(config)
        loop.start()
        try:
            _, kwargs = mock_krabby_mapper_cls.call_args
            assert kwargs["stm"] is True
        finally:
            loop.stop()


class TestParkourInferenceClientStm:
    def test_constructor_stores_stm_flag(self):
        client = ParkourInferenceClient(
            hal_client_config=HalClientConfig(
                observation_endpoint="inproc://x",
                command_endpoint="inproc://y",
            ),
            model_weights=MagicMock(),
            observation_dimensions=MagicMock(),
            robot_definition=KRABBY_HEX_DEFINITION,
            stm=True,
        )
        assert client._stm is True
