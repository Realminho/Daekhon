"""Camera-3 camera delta-Z endpoint survives saved and runtime settings."""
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


def test_old_manifest_and_empty_environment_use_negative_nineteen_point_five(tmp_path):
    manifest = tmp_path / "robots.toml"
    manifest.write_text('[[robot]]\nid="R1"\nsimulator=true\n', encoding="utf-8")
    assert load_seer_fleet(manifest)[0].post_charge_target_dz_mm == -19.5
    assert AutoChargeConfig().post_charge_target_dz_mm == -19.5
    with patch.dict(os.environ, {}, clear=True):
        assert AutoChargeConfig.from_env().post_charge_target_dz_mm == -19.5


@pytest.mark.parametrize("target_dz", [-100.0, -19.5, -5.25, 0.0])
def test_camera_endpoint_roundtrip_preserves_previous_distance_and_speed(tmp_path, target_dz):
    manifest = tmp_path / "robots.toml"
    robot = SeerRobotConfig(
        serial="R1", simulator=True, post_charge_target_dz_mm=target_dz,
        post_charge_push_distance_mm=3.5, post_charge_push_speed_mps=0.009,
        post_push_speed_mps=0.05,
    )
    save_seer_fleet(manifest, (robot,))
    restored = load_seer_fleet(manifest)[0]
    assert restored.post_charge_target_dz_mm == target_dz
    assert restored.post_charge_push_distance_mm == 3.5
    assert restored.post_charge_push_speed_mps == 0.009
    assert restored.post_push_speed_mps == 0.05
    assert AutoChargeConfig(post_charge_target_dz_mm=target_dz).post_charge_target_dz_mm == target_dz


@pytest.mark.parametrize("target_dz", [-100.1, 0.1, float("nan"), float("inf"), float("-inf")])
def test_nonfinite_and_out_of_range_camera_endpoint_cannot_be_saved_or_used(tmp_path, target_dz):
    with pytest.raises(ValueError, match="post_charge_target_dz_mm"):
        AutoChargeConfig(post_charge_target_dz_mm=target_dz)
    with pytest.raises(SeerFleetError, match="post_charge_target_dz_mm"):
        save_seer_fleet(tmp_path / "robots.toml", (
            SeerRobotConfig(serial="R1", simulator=True, post_charge_target_dz_mm=target_dz),
        ))
    assert not (tmp_path / "robots.toml").exists()
    with patch.dict(os.environ, {"SEER_POST_CHARGE_TARGET_DZ_MM": str(target_dz)}, clear=True):
        with pytest.raises(ValueError, match="post_charge_target_dz_mm"):
            AutoChargeConfig.from_env()


def test_camera_endpoint_environment_restores_an_operator_target():
    with patch.dict(os.environ, {"SEER_POST_CHARGE_TARGET_DZ_MM": "-22.75"}, clear=True):
        assert AutoChargeConfig.from_env().post_charge_target_dz_mm == -22.75


def test_cli_endpoint_reaches_runtime_environment_without_consuming_shared_args(monkeypatch):
    script = Path(__file__).resolve().parents[1] / "run_adapter.py"
    spec = importlib.util.spec_from_file_location("run_adapter_camera_dz_v14", script)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "ensure_hcl_files", lambda _: SimpleNamespace(extensions="unused", recipes="unused"))
    with patch.dict(os.environ, {}, clear=True):
        remaining = module._apply_seer_runtime_options([
            "--seer-post-charge-target-dz-mm", "-17.25", "--robot", "R1", "--simulator",
        ])
        assert remaining == ["--robot", "R1", "--simulator"]
        assert os.environ["SEER_POST_CHARGE_TARGET_DZ_MM"] == "-17.25"
        assert AutoChargeConfig.from_env().post_charge_target_dz_mm == -17.25
        assert AutoChargeConfig.from_env().post_charge_push_speed_mps == 0.02


@pytest.mark.asyncio
async def test_automatic_camera_three_receives_saved_camera_endpoint_and_speed(monkeypatch):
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
        enabled=True,post_charge_target_dz_mm=-24.0, post_charge_push_speed_mps=0.007,
    ))
    monkeypatch.setattr(service, "_begin_charge_cycle", lambda: None)
    monkeypatch.setattr(service, "_ensure_charger_automatic", AsyncMock())
    client._battery_known=True;client._battery=20.
    client._battery_last_accepted_at=__import__('time').monotonic()
    await service._auto_dock_charge_sequence()
    assert runner.await_args.kwargs["dock_mode"] == "marker_charge_creep"
    assert runner.await_args.kwargs["post_charge_target_dz_mm"] == -24.0
    assert runner.await_args.kwargs["post_charge_push_speed_mps"] == 0.007


def test_webui_direct_restart_restores_camera_endpoint_by_robot_ip(tmp_path, monkeypatch):
    import run_webui
    from test_run_webui_persistence import launch_args

    manifest = tmp_path / "robots.toml"
    save_seer_fleet(manifest, (
        SeerRobotConfig(serial="R1", vehicle_ip="192.168.192.5", post_charge_target_dz_mm=-27.5),
    ))
    monkeypatch.setattr(run_webui, "_runtime_fleet_path", lambda: manifest)
    restored = run_webui._restore_direct_robot_configs(launch_args(), ("192.168.192.5",))
    assert restored[0].post_charge_target_dz_mm == -27.5

