"""Offline coverage of camera-3 distance settings and the auto-charge handoff."""
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.auto_charge import AutoChargeConfig, SeerAutoChargeService
from seer_client.fleet import SeerFleetError, SeerRobotConfig, load_seer_fleet, save_seer_fleet
from seer_client.webui import _normalize_auto_charge_settings


@pytest.mark.parametrize("value", [0.0, 1.2, 5.0, 20.0])
def test_saved_distance_roundtrips_and_normalizes(tmp_path, value):
    path = tmp_path / "robots.toml"
    robot = SeerRobotConfig(serial="R1", simulator=True, post_charge_push_distance_mm=value)
    save_seer_fleet(path, (robot,))
    restored = load_seer_fleet(path)[0]
    assert restored.post_charge_push_distance_mm == value
    normalized = _normalize_auto_charge_settings({"post_charge_push_distance_mm": value})
    assert normalized["post_charge_push_distance_mm"] == value


def test_legacy_settings_keep_two_mm_default(tmp_path):
    path = tmp_path / "robots.toml"
    path.write_text('[[robot]]\nid="R1"\nsimulator=true\n', encoding="utf-8")
    assert load_seer_fleet(path)[0].post_charge_push_distance_mm == 2.0
    assert _normalize_auto_charge_settings({})["post_charge_push_distance_mm"] == 2.0


@pytest.mark.parametrize("value", [-0.1, 20.1, float("nan"), float("inf")])
def test_bad_distance_is_rejected_by_saved_and_runtime_settings(tmp_path, value):
    with pytest.raises(ValueError, match="post_charge_push_distance_mm"):
        AutoChargeConfig(post_charge_push_distance_mm=value)
    with pytest.raises(ValueError, match="post_charge_push_distance_mm"):
        _normalize_auto_charge_settings({"post_charge_push_distance_mm": value})
    with pytest.raises(SeerFleetError, match="post_charge_push_distance_mm"):
        save_seer_fleet(tmp_path / "robots.toml", (
            SeerRobotConfig(serial="R1", simulator=True, post_charge_push_distance_mm=value),))


def test_adapter_env_restores_distance(monkeypatch):
    monkeypatch.setenv("SEER_POST_CHARGE_PUSH_DISTANCE_MM", "3.2")
    assert AutoChargeConfig.from_env().post_charge_push_distance_mm == 3.2
    monkeypatch.setenv("SEER_POST_CHARGE_PUSH_DISTANCE_MM", "0")
    assert AutoChargeConfig.from_env().post_charge_push_distance_mm == 0


@pytest.mark.asyncio
async def test_auto_charge_forwards_the_saved_distance(monkeypatch):
    runner = AsyncMock(return_value="charging=true")
    monkeypatch.setattr("seer_client.dock_charge.run_dock_charge", runner)
    import time
    client = SimpleNamespace(_vda_position_provider=lambda: dict(
        last_node_id='LM1', x=0., y=0., theta=0., position_initialized=True,
        updated_at_mono=time.monotonic(), driving=False),
        position_to_native=float, angle_to_native=float)
    service = SeerAutoChargeService(client, AutoChargeConfig(enabled=True,post_charge_push_distance_mm=3.2))
    monkeypatch.setattr(service, "_begin_charge_cycle", lambda: None)
    monkeypatch.setattr(service, '_ensure_charger_automatic', AsyncMock())
    client._battery_known=True;client._battery=20.
    client._battery_last_accepted_at=__import__('time').monotonic()
    await service._auto_dock_charge_sequence()
    assert runner.await_args.kwargs["post_charge_push_distance_mm"] == 3.2
