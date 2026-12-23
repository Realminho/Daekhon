"""Camera-3 contact seating speed survives configuration and runtime handoffs."""
from __future__ import annotations

import importlib.util
import os
from pathlib import Path
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import pytest

from seer_client.auto_charge import AutoChargeConfig, SeerAutoChargeService
from seer_client.fleet import (
    SeerFleetError, SeerRobotConfig, load_seer_fleet, save_seer_fleet,
)


def test_legacy_robot_and_environment_keep_twenty_mm_per_second(tmp_path):
    manifest = tmp_path / "robots.toml"
    manifest.write_text('[[robot]]\nid="R1"\nsimulator=true\n', encoding="utf-8")
    assert load_seer_fleet(manifest)[0].post_charge_push_speed_mps == 0.02
    with patch.dict(os.environ, {}, clear=True):
        assert AutoChargeConfig.from_env().post_charge_push_speed_mps == 0.02
    assert AutoChargeConfig().post_charge_push_speed_mps == 0.02


@pytest.mark.parametrize("speed", [0.001, 0.0075, 0.02])
def test_speed_roundtrips_without_changing_legacy_pathnav_speed(tmp_path, speed):
    manifest = tmp_path / "robots.toml"
    robot = SeerRobotConfig(
        serial="R1", simulator=True, post_charge_push_speed_mps=speed,
        post_charge_push_distance_mm=4.0, post_push_speed_mps=0.05,
    )
    save_seer_fleet(manifest, (robot,))
    restored = load_seer_fleet(manifest)[0]
    assert restored.post_charge_push_speed_mps == speed
    assert restored.post_charge_push_distance_mm == 4.0
    assert restored.post_push_speed_mps == 0.05
    assert AutoChargeConfig(post_charge_push_speed_mps=speed).post_charge_push_speed_mps == speed


@pytest.mark.parametrize("speed", [0, -0.001, 0.0009, 0.0201, float("nan"), float("inf"), float("-inf")])
def test_invalid_speed_is_rejected_before_saved_or_runtime_use(tmp_path, speed):
    with pytest.raises(ValueError, match="post_charge_push_speed_mps"):
        AutoChargeConfig(post_charge_push_speed_mps=speed)
    with pytest.raises(SeerFleetError, match="post_charge_push_speed_mps"):
        save_seer_fleet(tmp_path / "robots.toml", (
            SeerRobotConfig(serial="R1", simulator=True, post_charge_push_speed_mps=speed),
        ))
    assert not (tmp_path / "robots.toml").exists()
    with patch.dict(os.environ, {"SEER_POST_CHARGE_PUSH_SPEED_MPS": str(speed)}, clear=True):
        with pytest.raises(ValueError, match="post_charge_push_speed_mps"):
            AutoChargeConfig.from_env()


def test_cli_speed_reaches_runtime_configuration_without_consuming_adapter_args(monkeypatch):
    script = Path(__file__).resolve().parents[1] / "run_adapter.py"
    spec = importlib.util.spec_from_file_location("run_adapter_post_charge_speed_v13", script)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "ensure_hcl_files", lambda _: SimpleNamespace(extensions="unused", recipes="unused"))
    with patch.dict(os.environ, {}, clear=True):
        remaining = module._apply_seer_runtime_options([
            "--seer-post-charge-push-speed-mps", "0.008", "--robot", "R1", "--simulator",
        ])
        assert remaining == ["--robot", "R1", "--simulator"]
        assert os.environ["SEER_POST_CHARGE_PUSH_SPEED_MPS"] == "0.008"
        assert AutoChargeConfig.from_env().post_charge_push_speed_mps == 0.008
        assert AutoChargeConfig.from_env().post_push_speed_mps == 0.02


@pytest.mark.asyncio
async def test_auto_charge_passes_independent_distance_and_speed_to_camera_three(monkeypatch):
    runner = AsyncMock(return_value="charging=true")
    monkeypatch.setattr("seer_client.dock_charge.run_dock_charge", runner)
    client = SimpleNamespace(
        _vda_position_provider=lambda: dict(
            last_node_id="LM1", x=0.0, y=0.0, theta=0.0,
            position_initialized=True, updated_at_mono=time.monotonic(), driving=False,
        ),
        position_to_native=float, angle_to_native=float,
    )
    service = SeerAutoChargeService(client, AutoChargeConfig(
        enabled=True,post_charge_push_distance_mm=3.5, post_charge_push_speed_mps=0.009,
        post_push_speed_mps=0.04,
    ))
    monkeypatch.setattr(service, "_begin_charge_cycle", lambda: None)
    monkeypatch.setattr(service, "_ensure_charger_automatic", AsyncMock())
    client._battery_known=True;client._battery=20.
    client._battery_last_accepted_at=__import__('time').monotonic()
    await service._auto_dock_charge_sequence()
    assert runner.await_args.kwargs["dock_mode"] == "marker_charge_creep"
    assert runner.await_args.kwargs["post_charge_push_distance_mm"] == 3.5
    assert runner.await_args.kwargs["post_charge_push_speed_mps"] == 0.009


def test_webui_direct_restart_restores_saved_speed_by_robot_ip(tmp_path, monkeypatch):
    import run_webui
    from test_run_webui_persistence import launch_args

    manifest = tmp_path / "robots.toml"
    save_seer_fleet(manifest, (
        SeerRobotConfig(serial="R1", vehicle_ip="192.168.192.5", post_charge_push_speed_mps=0.006),
    ))
    monkeypatch.setattr(run_webui, "_runtime_fleet_path", lambda: manifest)
    restored = run_webui._restore_direct_robot_configs(launch_args(), ("192.168.192.5",))
    assert restored[0].post_charge_push_speed_mps == 0.006

