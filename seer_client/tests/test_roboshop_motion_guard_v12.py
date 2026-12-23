"""v12 native velocity guards and RoboShop goals without named target/task ID."""
import math
from types import SimpleNamespace
from unittest.mock import AsyncMock
import pytest
from seer_client.charge_motion import wait_robot_stopped
from seer_client.navigation import SeerNavigationService
from seer_client.status import SeerStatusService
from test_cp_auto_charge_policy import setup
from test_charger_alarm_departure_only import prime_charging


def units(c, position="mm", angle="deg", vx=.001, vy=.0005, w=.005):
    factor = {"m": 1., "cm": .01, "mm": .001}[position]
    c.adapter_position_unit, c.adapter_orientation_unit = position, angle
    c.position_to_native = lambda v: float(v) * factor
    c.position_from_native = lambda v: float(v) / factor
    c.angle_to_native = math.radians if angle == "deg" else float
    c.angle_from_native = math.degrees if angle == "deg" else float
    c._vx, c._vy, c._w = vx / factor, vy / factor, c.angle_from_native(w)
    c._speed = math.hypot(vx, vy) / factor


@pytest.mark.parametrize("position,angle", [("m", "rad"), ("cm", "deg"), ("mm", "deg")])
def test_stop_guard_uses_native_units(monkeypatch, position, angle):
    c, s, charger = setup(monkeypatch, enabled=False)
    units(c, position, angle)
    assert s._robot_stopped()


@pytest.mark.asyncio
async def test_manual_charger_accepts_stationary_mm_deg_feedback(monkeypatch):
    from seer_client.mode3_charger import start_manual_contact_charger
    c, s, charger = setup(monkeypatch, enabled=False)
    units(c)
    c._dock_charge_in_progress = c._dock_charge_camera_aligned = True
    result = await start_manual_contact_charger(c, confirm_do2=AsyncMock(return_value=True))
    assert result["start_acknowledged"] and charger.manual


@pytest.mark.asyncio
async def test_cp_auto_recovery_is_not_blocked_by_display_units(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    prime_charging(c, s)
    units(c)
    c.send_command = AsyncMock(return_value={"ret_code": 0})
    await SeerNavigationService(c).goto_station("LM8")
    assert charger.calls == ["stop_charge", "automatic_mode"]
    assert c.send_command.await_count == 1


@pytest.mark.asyncio
@pytest.mark.parametrize("status_code", [1, 2, 3, 5, 6])
async def test_roboshop_coordinate_goal_is_detected_without_target_id_or_task_id(monkeypatch, status_code):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    status = SeerStatusService(c)
    status._apply_task({"task_status": 4, "task_type": 3, "target_id": "LM1"})
    prime_charging(c, s)
    s._camera_charge_completed_target = "LM1"
    status._apply_task({"task_status": status_code, "task_type": 1, "target_point": [4., 5., .1]})
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]


@pytest.mark.asyncio
async def test_roboshop_unfinished_path_is_used_when_target_id_is_empty(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    status = SeerStatusService(c)
    status._apply_task({"task_status": 4, "task_type": 3, "target_id": "LM1"})
    prime_charging(c, s)
    s._camera_charge_completed_target = "LM1"
    status._apply_task({"task_status": 5, "task_type": 3, "target_id": "", "unfinished_path": ["CP1", "LM8"]})
    await s.tick()
    assert charger.calls == ["stop_charge", "automatic_mode"]


@pytest.mark.asyncio
@pytest.mark.parametrize('stage', ['DO2_FEEDBACK', 'CHARGER_MANUAL_START'])
async def test_both_reported_stages_accept_small_mm_deg_feedback(monkeypatch, stage):
    from test_mode3_manual_charge_v10 import context, run
    c, s, charger = context(monkeypatch)
    query = c.io.query
    touched = []
    if stage == 'CHARGER_MANUAL_START':
        units(c)
        touched.append(stage)
    queries = 0
    async def io_feedback():
        nonlocal queries
        queries += 1
        result = await query()
        if stage == 'DO2_FEEDBACK' and queries >= 2:
            units(c)
            touched.append(stage)
        return result
    c.io.query = io_feedback
    await run(c)
    assert touched
    assert c._dock_charge_status['state'] == 'success'
    assert charger.calls == ['stop_charge', 'manual_mode', 'start_charge']
    assert c.io.cache.latest['DO'][0]['status'] is True


@pytest.mark.asyncio
async def test_real_status_waits_for_two_fresh_stopped_samples(monkeypatch):
    from seer_client.mode3_charger import start_manual_contact_charger
    c, s, charger = setup(monkeypatch, enabled=False)
    units(c, vx=.02, vy=0., w=0.)
    c._dock_charge_in_progress = c._dock_charge_camera_aligned = True
    responses = iter([{'vx': .02, 'vy': 0., 'w': 0.},
                      {'vx': .001, 'vy': 0., 'w': .005},
                      {'vx': .001, 'vy': 0., 'w': .005}])
    c.send_command = AsyncMock(side_effect=lambda name: next(responses))
    c.status_service = SeerStatusService(c)
    await start_manual_contact_charger(c, confirm_do2=AsyncMock(return_value=True))
    assert c.send_command.await_count == 3
    assert all(call.args == ('query_speed',) for call in c.send_command.await_args_list)
    assert charger.calls[-1] == 'start_charge'


@pytest.mark.asyncio
@pytest.mark.parametrize('bad', [{}, {'ret_code': 1, 'vx': 0, 'vy': 0, 'w': 0},
                              {'vx': float('nan'), 'vy': 0, 'w': 0}])
async def test_missing_or_failed_live_speed_never_starts_charging(monkeypatch, bad):
    from seer_client.mode3_charger import start_manual_contact_charger
    c, s, charger = setup(monkeypatch, enabled=False)
    units(c, vx=0, vy=0, w=0)
    c._dock_charge_in_progress = c._dock_charge_camera_aligned = True
    c.send_command = AsyncMock(return_value=bad)
    c.status_service = SeerStatusService(c)
    with pytest.raises(RuntimeError, match='MODE3_CHARGER_SAFETY_STOP.*API1005'):
        await start_manual_contact_charger(c, confirm_do2=AsyncMock(return_value=True))
    assert charger.calls == []


@pytest.mark.asyncio
@pytest.mark.parametrize('flag,reason', [('_emergency', 'EMERGENCY'), ('_blocked', 'BLOCKED'),
    ('_dock_charge_camera_aligned', 'PASS_NOT_CONFIRMED'), ('_dock_charge_in_progress', 'DOCK_NOT_ACTIVE'),
    ('_external_departure_override', 'EXTERNAL_DEPARTURE')])
async def test_hard_interlocks_still_stop_with_specific_reason(monkeypatch, flag, reason):
    from seer_client.mode3_charger import start_manual_contact_charger
    c, s, charger = setup(monkeypatch, enabled=False)
    units(c)
    c._dock_charge_in_progress = c._dock_charge_camera_aligned = True
    setattr(s if flag == '_external_departure_override' else c, flag,
            False if flag in ('_dock_charge_in_progress', '_dock_charge_camera_aligned') else True)
    with pytest.raises(RuntimeError, match='MODE3_CHARGER_SAFETY_STOP.*' + reason):
        await start_manual_contact_charger(c, confirm_do2=AsyncMock(return_value=True))
    assert charger.calls == []


@pytest.mark.asyncio
async def test_actual_motion_is_not_waived_by_unit_conversion(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False)
    units(c, vx=.02)
    assert not s._robot_stopped()
    with pytest.raises(RuntimeError, match='AMR_STOP_UNVERIFIED'):
        await wait_robot_stopped(c, timeout_s=.02)
    assert charger.calls == []


@pytest.mark.asyncio
@pytest.mark.parametrize('payload', [
    {'task_status': 5, 'task_type': 1, 'target_point': [1., 2., 0.]},
    {'task_status': 5, 'task_type': 1, 'target_point': [float('nan'), 5., 0.]},
    {'task_status': 5, 'task_type': 1, 'target_point': [4., 5.]},
    {'task_status': 5, 'task_type': 100, 'target_point': [4., 5., 0.]},
    {'task_status': 5, 'task_type': 3, 'target_id': '', 'unfinished_path': ['LM1']},
    {'task_status': 5, 'task_type': 3, 'target_id': '', 'unfinished_path': []},
])
async def test_cp_or_invalid_or_same_route_goal_keeps_charging(monkeypatch, payload):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    status = SeerStatusService(c)
    status._apply_task({'task_status': 4, 'task_type': 3, 'target_id': 'LM1'})
    prime_charging(c, s)
    s._camera_charge_completed_target = 'LM1'
    status._apply_task(payload)
    await s.tick()
    assert charger.calls == []
    assert charger.current == 2 and charger.manual


@pytest.mark.asyncio
async def test_first_stale_failed_coordinate_snapshot_only_seeds_baseline(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
    status = SeerStatusService(c)
    payload = {'task_status': 5, 'task_type': 1, 'target_point': [4., 5., 0.]}
    status._apply_task(payload)
    prime_charging(c, s)
    status._apply_task(payload)
    await s.tick()
    assert charger.calls == []


@pytest.mark.asyncio
async def test_small_mm_deg_noise_does_not_cut_verified_charge(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=True, manual=True, current=2)
    prime_charging(c, s)
    s._camera_charge_completed_target = 'LM1'
    units(c)
    for _ in range(3):
        await s.tick()
    assert charger.calls == []
    assert (2, False) not in c.io.calls


@pytest.mark.asyncio
async def test_unchanged_coordinate_goal_roundoff_and_path_progress_keep_charging(monkeypatch):
    for first, next_goal in [
        ({'task_type': 1, 'target_point': [4., 5., .1]},
         {'task_type': 1, 'target_point': [4.0000001, 5., .1000001]}),
        ({'task_type': 3, 'target_id': '', 'unfinished_path': ['CP1', 'LM7', 'LM8']},
         {'task_type': 3, 'target_id': '', 'unfinished_path': ['LM7', 'LM8']}),
    ]:
        c, s, charger = setup(monkeypatch, enabled=False, manual=True, current=2)
        status = SeerStatusService(c)
        status._apply_task({'task_status': 5, **first})
        prime_charging(c, s)
        status._apply_task({'task_status': 5, **next_goal})
        await s.tick()
        assert charger.calls == []

