from dataclasses import replace
import math
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.operator_charge_start import start
from seer_client import webui
from test_cp_auto_charge_policy import setup
from test_mode3_manual_stop_v17 import controller_state
from test_post_charge_dz_ui_v14 import ui
from test_post_charge_speed_ui_v13 import Handler


def parked_lm1(monkeypatch, *, distance_mm=12.79):
    vehicle, manager, charger = setup(monkeypatch, manual=True)
    manager.config = replace(manager.config, charge_cp='LM1', low_soc=50., high_soc=90.,
        dock_position_tolerance_mm=20., dock_angle_tolerance_deg=2.,
        dock_release_position_tolerance_mm=30., dock_release_angle_tolerance_deg=4.,
        dock_confirm_count=3)
    vehicle._station = vehicle._vda_node = 'LM1'
    vehicle._map_nodes = {'LM1': (1., 2., 0.)}
    vehicle._x, vehicle._y, vehicle._th = 1., 2. + distance_mm / 1000., math.radians(.372)
    vehicle._battery = 65.
    vehicle._charging = False
    vehicle.io.cache.latest = {'DO': [{'id': 2, 'status': False, 'valid': True}]}
    return vehicle, manager, charger


@pytest.mark.asyncio
async def test_manual_request_can_start_between_low_and_high_after_prior_high_stop(monkeypatch):
    vehicle, manager, charger = parked_lm1(monkeypatch)
    manager._high_soc_stop_latched = True
    monkeypatch.setattr(manager, 'start', lambda: None)
    await start(vehicle)
    assert charger.calls == ['start_charge']
    assert manager._actual_do_state(2) is True
    assert manager._charge_keep_diagnostic['state'] == 'START_REQUESTED'
    assert not manager._high_soc_stop_latched and manager._auto_cycle_active
    assert not vehicle.navigation.calls


@pytest.mark.asyncio
async def test_manual_request_respects_current_high_cutoff(monkeypatch):
    vehicle, manager, charger = parked_lm1(monkeypatch)
    vehicle._battery = 90.
    with pytest.raises(RuntimeError, match='High SOC 이상'):
        await start(vehicle)
    assert not charger.calls and (2, True) not in vehicle.io.calls


@pytest.mark.asyncio
async def test_unsuccessful_manual_override_leaves_previous_high_stop_intent(monkeypatch):
    vehicle, manager, _ = parked_lm1(monkeypatch)
    manager._high_soc_stop_latched = True
    vehicle.io.query.return_value = {}
    vehicle.io.query.side_effect = None
    with pytest.raises(RuntimeError, match='DO2 ON 실출력 미확인'):
        await start(vehicle)
    assert manager._high_soc_stop_latched and not manager._auto_cycle_active


@pytest.mark.asyncio
async def test_confirmed_manual_charge_restores_do5_without_navigation(monkeypatch):
    vehicle, manager, charger = parked_lm1(monkeypatch)
    vehicle.status_service = SimpleNamespace(get_battery=AsyncMock(
        side_effect=[{'charging': False}, {'charging': True}]))
    monkeypatch.setattr(manager, 'start', lambda: None)
    await start(vehicle)
    assert charger.calls == ['start_charge']
    assert manager._actual_do_state(5) is True
    assert manager._charge_keep_diagnostic['state'] == 'CHARGING'
    assert not vehicle.navigation.calls


@pytest.mark.asyncio
@pytest.mark.parametrize('distance,expected', [(12.79, True), (20.5, False)])
async def test_do5_startup_at_lm1_uses_configured_limits_even_above_low(monkeypatch, distance, expected):
    vehicle, manager, charger = parked_lm1(monkeypatch, distance_mm=distance)
    for _ in range(3):
        await manager.tick()
    assert manager._actual_do_state(5) is expected
    assert (2, True) not in vehicle.io.calls and not charger.calls and not vehicle.navigation.calls


@pytest.mark.parametrize('row,blocked', [
    (dict(amr_move=False, amr_moving=False), False),
    (dict(amr_move=True, amr_targetP='LM5', amr_move_complete=True, amr_moving=False), False),
    (dict(amr_move=True, amr_targetP='LM5', amr_move_complete=False, amr_moving=False), True),
])
def test_charger_start_uses_sql_command_state_not_sql_connection(monkeypatch, ui, row, blocked):
    _, web = ui
    status = dict(enabled=True, connected=True, active={}, row=row, config={'robot_key': 'seer:R1'})
    monkeypatch.setattr(web, '_seer_sql_bridge', SimpleNamespace(status=lambda: status))
    controller_state(monkeypatch, web, dict(auto_charge_cp='LM1', auto_charge_work_active=False, task_status=4))
    monkeypatch.setattr(web, '_monitor_snapshot', lambda key: SimpleNamespace(connection_state='ONLINE'))
    monkeypatch.setattr(webui, '_charger_do_feedback', lambda *args: dict(known=True, state=True))
    start_calls = []

    def start_via_adapter(*args):
        start_calls.append(args[-1])
        return True, 'accepted', 'manual-sql-idle'

    monkeypatch.setattr(webui, '_charger_start_via_adapter', start_via_adapter)
    monkeypatch.setattr(webui, '_charger_execute_sequence',
        lambda *args, **kwargs: pytest.fail('Configured CP must use the Adapter charging action'))
    handler = Handler('/seer/charger/manual')
    web._dispatch_post(handler, dict(csrf_token=web._csrf, key='seer:R1', action='start_charge',
                                   safety_confirmed='true'))
    code, result = handler.response
    if blocked:
        assert code == 409 and result['block_code'] == 'SQL_MOVE_OR_DOCK_PENDING'
        assert 'LM5' in result['error'] and not start_calls
    else:
        assert code == 202 and result['pending'] and start_calls == ['seer:R1']


def test_action_form_starts_charge_while_sql_is_idle_without_disconnect(monkeypatch, ui):
    _, web = ui
    sql = SimpleNamespace(status=lambda: dict(enabled=True, connected=True, active={},
        row=dict(amr_move=False, amr_moving=False), config={'robot_key': 'seer:R1'}),
        disconnect=lambda **kwargs: pytest.fail('Idle SQL must stay connected for manual START'))
    monkeypatch.setattr(web, '_seer_sql_bridge', sql)
    dispatched = []
    monkeypatch.setattr(web, '_post_action',
        lambda handler, key, form: dispatched.append((key, form['action_type'])))
    handler = Handler('/adapter/seer%3AR1/action')
    web._dispatch_post(handler, dict(csrf_token=web._csrf, action_type='seerStartCharging'))
    assert dispatched == [('seer:R1', 'seerStartCharging')]
