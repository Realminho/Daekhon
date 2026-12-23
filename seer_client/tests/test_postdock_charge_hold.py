"""Post-charge hold must not confuse missing VDA or stale caches with departure."""
import time
import json
from types import SimpleNamespace

import pytest

from test_charger_alarm_departure_only import prime_charging
from test_cp_auto_charge_policy import setup


def frozen_vda(c, monkeypatch):
    import seer_client.vda_position as vda
    clock = [time.monotonic()]
    stamp = clock[0]
    monkeypatch.setattr(vda, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
    c._vda_position_provider = lambda: {
        'last_node_id': 'CP1', 'x': c._x, 'y': c._y, 'theta': c._th,
        'position_initialized': True, 'updated_at_mono': stamp, 'driving': False}
    return clock


@pytest.mark.asyncio
async def test_stationary_charging_does_not_cut_do2_when_vda_expires_after_three_seconds(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    prime_charging(c, s)
    clock = frozen_vda(c, monkeypatch)
    await s.tick()
    for dt in [2.9, 3.1, 5., 10., 30.]:
        clock[0] += dt
        await s.tick()
    assert (2, False) not in c.io.calls
    assert s._dock_charge_verified
    assert charger.calls == [] and charger.current == 2


@pytest.mark.asyncio
async def test_last_node_label_change_alone_is_not_physical_departure(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    prime_charging(c, s)
    c._vda_node = 'LM8'
    for _ in range(3):
        await s.tick()
    assert (2, False) not in c.io.calls
    assert s._dock_charge_verified
    assert charger.calls == []


@pytest.mark.asyncio
async def test_leftover_active_approach_task_after_success_is_not_a_new_departure(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    prime_charging(c, s)
    s.confirm_camera_charge()  # Capture the actual completed approach target.
    c._task_status = 2
    await s.tick()
    assert not s._charger_cp_departure_requested
    assert (2, False) not in c.io.calls
    assert charger.calls == []


@pytest.mark.asyncio
async def test_charge_telemetry_gap_with_missing_vda_does_not_cut_verified_output(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    prime_charging(c, s)
    c._vda_position_provider = lambda: None
    c._charging = False
    await s.tick()
    await s.tick()
    assert s._dock_charge_verified
    assert (2, False) not in c.io.calls
    assert charger.calls == []


@pytest.mark.asyncio
async def test_high_soc_still_cuts_charge_and_records_reason_with_expired_vda(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    prime_charging(c, s)
    c._vda_position_provider = lambda: None
    c._battery = 85
    await s.tick()
    assert (2, False) in c.io.calls
    assert charger.calls == ['stop_charge', 'automatic_mode']
    assert s.last_charge_off['reason'] == 'HIGH_SOC'
    assert s.last_charge_off['soc'] == 85
    assert s.last_charge_off['high_soc'] == 80
    assert not s.last_charge_off['vda_available']


@pytest.mark.asyncio
@pytest.mark.parametrize('axis,value', [('_vx', .05), ('_vy', .05), ('_w', .03), ('_emergency', True)])
async def test_passive_motion_keeps_charge_and_emergency_still_releases(monkeypatch, axis, value):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    prime_charging(c, s)
    setattr(c, axis, value)
    await s.tick()
    if axis == '_emergency':
        assert (2, False) in c.io.calls and not s._dock_charge_verified
        assert s.last_charge_off['reason'] == 'EMERGENCY'
    else:
        assert (2, False) not in c.io.calls and s._dock_charge_verified
        assert not s.last_charge_off
        assert charger.current == 2


@pytest.mark.asyncio
async def test_explicit_cp_departure_is_still_recovered_after_vda_expiry(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    prime_charging(c, s)
    s.note_navigation_departure('LM8')
    c._vda_position_provider = lambda: None
    await s.tick()
    assert charger.calls == ['stop_charge', 'automatic_mode']
    assert (2, False) in c.io.calls
    assert s.last_charge_off['reason'] == 'CP_DEPARTURE_ALARM_RECOVERY'


@pytest.mark.asyncio
async def test_passive_pose_changes_do_not_end_charging_without_a_departure_request(monkeypatch):
    import seer_client.vda_position as vda
    c, s, charger = setup(monkeypatch, enabled=True, manual=True, current=2)
    prime_charging(c, s)
    s._dock_was_charging = True
    c._charging = False
    c._x += .04  # Beyond the configured 15mm release tolerance.
    clock = [time.monotonic()]
    stamp = [clock[0]]
    monkeypatch.setattr(vda, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
    c._vda_position_provider = lambda: {
        'last_node_id': 'CP1', 'x': c._x, 'y': c._y, 'theta': 0.,
        'position_initialized': True, 'updated_at_mono': stamp[0], 'driving': False}
    await s.tick()
    await s.tick()  # Re-reading the same frame is not another observation.
    assert (2, False) not in c.io.calls
    clock[0] += .1
    stamp[0] = clock[0]
    await s.tick()
    assert (2, False) not in c.io.calls
    assert s._dock_charge_verified and not s.last_charge_off
    assert charger.calls == []


def test_off_request_reason_remains_in_controller_cache_after_other_status_changes(monkeypatch, tmp_path):
    from seer_client.status import write_controller_status_cache
    c, s, charger = setup(monkeypatch)
    c._battery = 85
    s.record_charge_off('HIGH_SOC', 'High SOC 정상 종료')
    s._set_decision_reason('후속 상태 갱신')
    path = tmp_path / 'status.json'
    write_controller_status_cache(path, c)
    cache = json.loads(path.read_text(encoding='utf-8'))
    assert cache['auto_charge_last_off']['reason'] == 'HIGH_SOC'
    assert cache['auto_charge_last_off']['soc'] == 85
    assert cache['auto_charge_last_off']['high_soc'] == 80
    assert 'High SOC 정상 종료' in cache['auto_charge_last_off_text']
