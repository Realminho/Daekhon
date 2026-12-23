"""LM1 is the completed dock; LM6 is only the approach point. Offline IO."""
import asyncio
import time
from dataclasses import replace
from unittest.mock import AsyncMock

import pytest

from test_cp_auto_charge_policy import setup


def lm1(monkeypatch):
    client, service, charger = setup(monkeypatch)
    service.config = replace(service.config, charge_cp='LM1', dock_charge_landmark='LM6',
                             low_soc=90., high_soc=91.)
    client._battery = 88.
    client._vda_node, client._station = 'LM1', 'CP7'
    client._map_nodes = {'LM1': (1., 2., 0.), 'LM6': (.7, 2., 0.)}
    return client, service, charger


@pytest.mark.asyncio
@pytest.mark.parametrize('node', ['LM1', 'lm1', ' LM1 '])
async def test_low90_high91_soc88_vda_lm1_direct_charge_without_landmark_or_camera(monkeypatch, node):
    c, s, charger = lm1(monkeypatch)
    c._vda_node = node
    runner = AsyncMock(side_effect=AssertionError('must not approach LM6'))
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge', runner)
    await s.tick()
    assert s._cp_charge_started and charger.manual and charger.current == 2
    assert (2, True) in c.io.calls
    assert charger.calls == ['stop_charge', 'manual_mode', 'start_charge']
    assert not c.navigation.calls and s._dock_charge_task is None
    runner.assert_not_awaited()
    assert s._cp_location_status['configured_cp'] == 'LM1'
    assert s._cp_location_status['approach_blocked']


@pytest.mark.asyncio
async def test_camera_policy_entry_also_prioritizes_lm1_direct_charge(monkeypatch):
    c, s, charger = lm1(monkeypatch)
    await s._tick_auto_camera_charge()
    assert s._cp_charge_started and charger.current == 2
    assert not c.navigation.calls and s._dock_charge_task is None


@pytest.mark.asyncio
@pytest.mark.parametrize('pose_state', ['uninitialized', 'missing_coordinates'])
async def test_restart_fresh_vda_lm1_needs_no_previous_charge_or_pose_anchor(monkeypatch, pose_state):
    c, s, charger = lm1(monkeypatch)
    c._location_known = False
    provider = c._vda_position_provider
    def sample():
        current = provider()
        if pose_state == 'missing_coordinates':
            current.pop('x');current.pop('y');current.pop('theta')
        return current
    c._vda_position_provider = sample
    assert s._cp_direct_position is None and not s._dock_charge_verified
    assert not c._charging and not s._dock_latched
    await s.tick()
    assert charger.manual and charger.current == 2 and s._cp_charge_started
    assert (2, True) in c.io.calls
    assert s._dock_charge_task is None and not c.navigation.calls
    assert s._cp_location_status['source'] == 'VDA_LAST_NODE'
    assert not s._cp_location_status['pose_available']


@pytest.mark.asyncio
async def test_stale_vda_lm1_after_restart_cannot_start_charge_or_approach(monkeypatch):
    c, s, charger = lm1(monkeypatch)
    old = c._vda_position_provider()
    old['updated_at_mono'] = time.monotonic() - 10.
    c._vda_position_provider = lambda: old
    await s.tick()
    assert not charger.calls and not c.navigation.calls and s._dock_charge_task is None


@pytest.mark.asyncio
async def test_owned_sequence_classifies_cp_without_auto_preparation(monkeypatch):
    c, s, charger = lm1(monkeypatch)
    checks = []
    original = s._ensure_charger_automatic

    async def prepare():
        checks.append(s._cp_location_status['configured_cp'])
        assert c._dock_flight_status['kind'] == 'CP_CHARGE'
        await original()

    monkeypatch.setattr(s, '_ensure_charger_automatic', prepare)
    await s._auto_dock_charge_sequence()
    assert not checks and charger.current == 2
    assert 'automatic_mode' not in charger.calls
    assert not c.navigation.calls and not s._dock_charge_verified


@pytest.mark.asyncio
async def test_pending_cp_charge_node_change_at_same_pose_cannot_reapproach_lm6(monkeypatch):
    c, s, charger = lm1(monkeypatch)
    runner = AsyncMock(return_value='unexpected camera approach')
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge', runner)
    await s.tick()
    assert not c._charging  # BMS has not yet confirmed charger START.
    c._vda_node = 'LM6'  # Fresh metadata, no physical movement.
    await s.tick()
    await asyncio.sleep(0)
    assert s._cp_charge_started and charger.current == 2
    assert s._dock_charge_task is None and not c.navigation.calls
    assert s._cp_location_status['source'] == 'CP_DIRECT_STATIONARY_POSE'
    runner.assert_not_awaited()


@pytest.mark.asyncio
async def test_failed_cp_start_remains_cp_retry_when_metadata_changes(monkeypatch):
    c, s, charger = lm1(monkeypatch)
    runner = AsyncMock()
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge', runner)
    original = charger.send

    def fail(ip, action, **opts):
        if action == 'start_charge':
            raise TimeoutError('START feedback missing')
        return original(ip, action, **opts)

    monkeypatch.setattr('seer_client.charger_app_manual.send_charger_control', fail)
    await s.tick()
    assert 'CP 자동충전 실패' in s.decision_reason
    c._vda_node = 'LM6'
    await s.tick()
    assert s._dock_charge_task is None and not c.navigation.calls
    assert s._cp_direct_position
    runner.assert_not_awaited()


@pytest.mark.asyncio
async def test_cp_session_waits_for_missing_vda_without_fabricating_charge_success(monkeypatch):
    c, s, charger = lm1(monkeypatch)
    await s.tick()
    previous = list(charger.calls)
    c._vda_position_provider = lambda: None
    await s.tick()
    assert charger.calls == previous and not c.navigation.calls
    assert s._dock_charge_task is None and 'LM 재이동 금지' in s.decision_reason
    assert not s._cp_location_status['at_charge_cp']


@pytest.mark.asyncio
async def test_direct_cp_hold_releases_after_two_fresh_physical_departure_samples(monkeypatch):
    c, s, charger = lm1(monkeypatch)
    await s.tick()
    c._vda_node = 'LM6'
    c._x -= .3
    assert not s._at_charge_cp()
    assert s._cp_location_status['approach_blocked']
    assert not s._at_charge_cp()
    assert not s._cp_location_status['approach_blocked']
    assert s._cp_direct_position is None


@pytest.mark.asyncio
async def test_same_stale_departure_pose_sample_cannot_clear_direct_position(monkeypatch):
    c, s, charger = lm1(monkeypatch)
    await s.tick()
    provider = c._vda_position_provider
    c._vda_node, c._x = 'LM6', .7
    frozen = provider()
    c._vda_position_provider = lambda: frozen
    for _ in range(4):
        assert not s._at_charge_cp()
        assert s._cp_location_status['approach_blocked']


@pytest.mark.asyncio
@pytest.mark.parametrize('unsafe', ['emergency', 'blocked', 'moving', 'auto_off', 'high_soc', 'departure'])
async def test_direct_cp_does_not_bypass_charge_interlocks(monkeypatch, unsafe):
    c, s, charger = lm1(monkeypatch)
    if unsafe == 'emergency':c._emergency = True
    elif unsafe == 'blocked':c._blocked = True
    elif unsafe == 'moving':c._speed = .1
    elif unsafe == 'auto_off':s.config = replace(s.config, enabled=False)
    elif unsafe == 'high_soc':c._battery = 91.
    elif unsafe == 'departure':s._external_departure_override = True
    await s.tick()
    assert 'start_charge' not in charger.calls and not c.navigation.calls
    assert (2, True) not in c.io.calls


@pytest.mark.asyncio
async def test_cp_high91_stops_charge_and_keeps_dock_signal(monkeypatch):
    c, s, charger = lm1(monkeypatch)
    await s.tick()
    c._charging = True
    await s.tick()
    assert s._dock_signal_state is True
    c._battery = 91.
    await s.tick()
    assert charger.current == 0 and not charger.manual
    assert s._actual_do_state(2) is False and s._dock_signal_state is True
    assert s._high_soc_stop_latched


@pytest.mark.asyncio
async def test_genuine_lm6_still_uses_camera_algorithm(monkeypatch):
    c, s, charger = lm1(monkeypatch)
    c._vda_node, c._x = 'LM6', .7
    runner = AsyncMock(return_value='dock_charge 완료: charging=true 확인, DO2 ON')
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge', runner)
    await s.tick()
    await s._dock_charge_task
    runner.assert_awaited_once()
    assert runner.call_args.kwargs['landmark'] == 'LM6'
    assert not s._cp_charge_started
