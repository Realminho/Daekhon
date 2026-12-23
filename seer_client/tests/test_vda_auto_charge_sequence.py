"""Offline VDA location, CP manual charge, AUTO readiness and 52204 policy."""
import asyncio
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client.auto_charge import AutoChargeConfig, SeerAutoChargeService, ChargerPreparationError
from seer_client.dock_charge import run_dock_charge
from mode3_test_helpers import legacy_distance_dock
run_dock_charge = legacy_distance_dock(run_dock_charge)
from seer_client.vda_position import bind_adapter_vda_position, location, point_match
from test_cp_auto_charge_policy import setup, Charger
from test_marker_mode_folder_isolation import Vehicle


@pytest.mark.asyncio
async def test_vda_cp_ignores_different_controller_station_and_skips_camera(monkeypatch):
    c, s, charger = setup(monkeypatch)
    c._vda_node, c._station = 'CP1', 'LM8'
    camera = AsyncMock()
    monkeypatch.setattr(s, '_auto_dock_charge_sequence', camera)
    await s.tick()
    assert charger.calls == ['stop_charge', 'manual_mode', 'start_charge']
    assert charger.manual and s._cp_charge_started
    assert not c.navigation.calls
    camera.assert_not_called()


@pytest.mark.asyncio
async def test_controller_cp_cannot_replace_missing_vda_position(monkeypatch):
    c, s, charger = setup(monkeypatch)
    c._vda_position_provider = lambda: None
    await s.tick()
    assert charger.calls == []
    assert not c.navigation.calls
    assert s._dock_charge_task is None
    assert 'VDA' in s.decision_reason


@pytest.mark.asyncio
@pytest.mark.parametrize('vda_node,expected_nav', [('LM1', []), ('LM8', ['LM1'])])
async def test_vda_landmark_decides_immediate_or_navigate_then_camera3(monkeypatch, vda_node, expected_nav):
    import seer_client.dock_charge as docking
    import seer_client.charger_app_manual as app
    import seer_client.webui as web
    v = Vehicle()
    v._station = 'WRONG_CONTROLLER_POINT'
    v._vda_node = vda_node
    v._battery_known, v._battery, v._task_status = True, 20., 4
    v.robot_ip = '192.0.2.40'
    v.is_connected = lambda: True
    charger = Charger(manual=True)
    monkeypatch.setattr(app, 'read_charger_app_status', charger.read)
    monkeypatch.setattr(app, 'send_charger_control', charger.send)
    monkeypatch.setattr(web, 'read_charger_app_status', charger.read)
    monkeypatch.setattr(web, 'send_charger_control', charger.send)
    monkeypatch.setattr(web.time, 'sleep', lambda _: None)
    nav, camera_modes = [], []

    async def goto(name):
        assert not charger.manual  # physical AUTO before LM motion
        nav.append(name)
        v._vda_node = name

    async def camera(vehicle, **opts):
        assert not charger.manual
        camera_modes.append((opts['dock_mode'], opts['marker_target_mode']))
        return SimpleNamespace(success=True)

    v.navigation.goto_station = goto
    v.wait_navigation_terminal = AsyncMock(return_value={'target_id': 'LM1', 'task_status': 4})
    original = run_dock_charge

    async def run(vehicle, **opts):
        assert opts['arrival_check_mode'] == 'vda'
        opts['post_charge_target_dz_mm'] = None
        return await original(vehicle, dock_runner=camera, **opts)

    monkeypatch.setattr(docking, 'run_dock_charge', run)
    service = SeerAutoChargeService(v, AutoChargeConfig(enabled=True, mode='dock_charge',
        charger_ip='192.0.2.41', dock_charge_landmark='LM1', low_soc=30, high_soc=80))
    v.auto_charge = service
    service.start = lambda: None
    service._auto_cycle_active = True
    await service._auto_dock_charge_sequence()
    assert nav == expected_nav
    assert camera_modes == [('marker', 'marker_charge_creep')]
    assert charger.calls == ['stop_charge', 'automatic_mode', 'stop_charge', 'manual_mode', 'start_charge']
    assert service._dock_charge_verified
    assert v._dock_charge_status['source'] == 'VDA_LAST_NODE'
    assert v._dock_charge_status['post_charge_push_commanded_mm'] == 2.


@pytest.mark.asyncio
async def test_direct_cp_starts_in_existing_manual_mode_and_high_sends_stop_then_auto(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True, current=2)
    c._vda_node, c._station = 'CP1', 'LM8'
    await s.tick()
    assert charger.calls == ['start_charge']
    assert charger.manual
    c._battery = 85
    c._charging = True
    await s.tick()
    assert charger.calls[-2:] == ['stop_charge', 'automatic_mode']
    assert not charger.manual and charger.current == 0
    assert s._high_soc_restore_done
    count = len(charger.calls)
    await s.tick()
    assert len(charger.calls) == count


@pytest.mark.asyncio
async def test_high_soc_still_sends_explicit_stop_button_when_output_already_stopped(monkeypatch):
    c, s, charger = setup(monkeypatch)
    c._battery = 85
    await s.tick()
    assert charger.calls == ['stop_charge', 'automatic_mode']


@pytest.mark.asyncio
async def test_no_navigation_or_charge_when_physical_auto_cannot_be_confirmed(monkeypatch):
    import seer_client.webui as web
    c, s, charger = setup(monkeypatch, manual=True)
    c._vda_node = 'LM8'

    def no_mode_change(ip, action, **kwargs):
        charger.calls.append(action)
        return {'acknowledged': True, 'message': 'ack only', 'response_json': {}}

    monkeypatch.setattr(web, 'send_charger_control', no_mode_change)
    with pytest.raises(ChargerPreparationError):
        await s._auto_dock_charge_sequence()
    assert not c.navigation.calls
    assert 'start_charge' not in charger.calls
    assert 'automatic_mode' in charger.calls


@pytest.mark.asyncio
async def test_cp_changed_during_charger_read_prevents_manual_start(monkeypatch):
    import seer_client.charger_app_manual as app
    c, s, charger = setup(monkeypatch, manual=True)

    def depart(*args, **kwargs):
        c._vda_node = 'LM8'
        return charger.read(*args, **kwargs)

    monkeypatch.setattr(app, 'read_charger_app_status', depart)
    await s.tick()
    assert 'start_charge' not in charger.calls
    assert not s._cp_charge_started


@pytest.mark.asyncio
@pytest.mark.parametrize('enabled', [False, True])
async def test_52204_away_from_cp_without_departure_does_not_control_charger(monkeypatch, enabled):
    c, s, charger = setup(monkeypatch, enabled=enabled, manual=True, current=2)
    c._vda_node = c._station = 'LM8'
    c._battery = 50
    c._controller_alarms = {'errors': [{'code': 52204, 'desc': 'Status is -3. charging pile is in manual mode'}]}
    c._controller_alarms_at = time.monotonic()
    await s.tick()
    assert charger.calls == []
    assert charger.manual and charger.current == 2
    assert c.navigation.calls == []
    await s.tick()
    assert charger.calls == []
    assert not s._charger_departure_recovery_hold
    c._controller_alarms = {'errors': []}
    c._controller_alarms_at = time.monotonic()
    c._battery = 50
    await s.tick()
    assert not s._charger_departure_recovery_hold
    assert charger.calls == []


@pytest.mark.asyncio
async def test_52204_waits_until_robot_is_stationary(monkeypatch):
    c, s, charger = setup(monkeypatch, enabled=False, manual=True)
    s.note_navigation_departure('LM8')
    c._vx = .05
    c._controller_alarms = {'errors': [{'code': 52204, 'desc': 'manual -3'}]}
    c._controller_alarms_at = time.monotonic()
    await s.tick()
    assert charger.calls == []
    c._vx = 0.
    await s.tick()
    assert charger.calls == ['stop_charge', 'automatic_mode']


def test_vda_provider_reads_published_state_units_and_rejects_stale_or_uninitialized_pose(monkeypatch):
    import seer_client.vda_position as module
    clock = [10.]
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
    pose = SimpleNamespace(x=1000., y=2000., theta=90., position_initialized=True, map_id='M')
    adapter = SimpleNamespace(state=SimpleNamespace(last_node_id='CP4', agv_position=pose, driving=False), state_header_id=1)
    vehicle = SimpleNamespace(_station='LM9', _location_known=True,
        position_to_native=lambda x: x/1000., angle_to_native=lambda th: th*3.141592653589793/180.)
    bind_adapter_vda_position(adapter, vehicle)
    sample = location(vehicle)
    assert sample['last_node_id'] == 'CP4'
    assert sample['pose_native'] == pytest.approx((1., 2., 1.5707963267948966))
    assert point_match(vehicle, 'CP4')[0]
    clock[0] = 14.
    assert location(vehicle) is None
    adapter.state_header_id = 2
    assert location(vehicle) is not None
    pose.position_initialized = False
    assert location(vehicle) is None


@pytest.mark.asyncio
async def test_auto_mode_readback_rechecks_late_vda_cp_before_landmark_motion(monkeypatch):
    c, s, charger = setup(monkeypatch)
    c._vda_node = 'LM8'
    prepared = []

    async def ready():
        prepared.append(True)
        c._vda_node = 'CP1'

    monkeypatch.setattr(s, '_ensure_charger_automatic', ready)
    await s._auto_dock_charge_sequence()
    assert prepared
    assert not c.navigation.calls
    assert charger.calls[-2:] == ['manual_mode', 'start_charge']
    assert s._cp_charge_started
    assert not s._dock_charge_verified


@pytest.mark.asyncio
async def test_auto_mode_preparation_failure_retries_without_camera_fault_latch(monkeypatch):
    c, s, charger = setup(monkeypatch)
    c._vda_node = 'LM8'
    runner = AsyncMock(side_effect=ChargerPreparationError('AUTO status pending'))
    monkeypatch.setattr(s, '_auto_dock_charge_sequence', runner)
    await s.tick()
    await asyncio.sleep(0)
    await s.tick()
    assert not s._dock_charge_fault_latched
    assert runner.await_count == 1
    await s.tick()
    assert runner.await_count == 1
    assert not c.navigation.calls
    assert charger.calls == []


@pytest.mark.asyncio
async def test_departure_alarm_recovery_cancels_only_owned_camera_before_charger_commands(monkeypatch):
    import seer_client.webui as web
    c, s, charger = setup(monkeypatch, manual=True)
    s._external_departure_override = True  # Explicit CP departure authorizes cancellation.
    c._dock_charge_in_progress = True
    stopped = asyncio.Event()

    async def camera():
        try:
            await asyncio.Event().wait()
        finally:
            c._dock_charge_in_progress = False
            stopped.set()

    s._dock_charge_task = asyncio.create_task(camera())
    await asyncio.sleep(0)
    original = charger.send

    def after_stop(ip, action, **kwargs):
        assert stopped.is_set()
        return original(ip, action, **kwargs)

    monkeypatch.setattr(web, 'send_charger_control', after_stop)
    c._controller_alarms = {'errors': [{'code': 52204, 'desc': 'manual -3'}]}
    c._controller_alarms_at = time.monotonic()
    await s.tick()
    assert s._dock_charge_task is None
    assert charger.calls == ['stop_charge', 'automatic_mode']
    assert not c.navigation.calls


@pytest.mark.asyncio
async def test_registered_charger_polls_alarm_api_away_from_cp_at_bounded_rate():
    from seer_client.client import SeerClient
    from seer_client.protocol import ApiNumber, ApiPort
    client = SeerClient('192.0.2.40', ports=())
    client._station = 'LM8'
    client.auto_charge = SeerAutoChargeService(client, AutoChargeConfig(charger_ip='192.0.2.41'))

    async def request(api, body):
        if api == ApiNumber.STATUS_ALARM:
            return {'errors': [{'code': 52204, 'desc': 'manual -3'}]}
        assert api == ApiNumber.STATUS_ALL1
        return {'task_status': 4, 'target_id': 'LM8', 'blocked': False, 'charging': False}

    conn = SimpleNamespace(request=AsyncMock(side_effect=request))
    client._ports = {ApiPort.STATE: conn}
    await client.status_service.poll_once()
    await client.status_service.poll_once()
    assert client._controller_alarms['errors'][0]['code'] == 52204
    assert sum(call.args[0] == ApiNumber.STATUS_ALARM for call in conn.request.await_args_list) == 1


@pytest.mark.asyncio
async def test_cp_can_charge_after_a_confirmed_stable_failed_task(monkeypatch):
    c, s, charger = setup(monkeypatch)
    c._task_status = 5
    c.get_task_status = AsyncMock(return_value={'task_status': 5})
    s._terminal_status_value = 5
    s._terminal_status_since = time.monotonic()-4.
    await s.tick()
    assert c.get_task_status.await_count >= 1
    assert charger.calls[-2:] == ['manual_mode', 'start_charge']
    assert s._cp_charge_started


@pytest.mark.asyncio
async def test_cp_does_not_charge_if_failed_task_is_actually_still_running(monkeypatch):
    c, s, charger = setup(monkeypatch)
    c._task_status = 5
    c.get_task_status = AsyncMock(return_value={'task_status': 2})
    s._terminal_status_value = 5
    s._terminal_status_since = time.monotonic()-4.
    await s.tick()
    assert charger.calls == []
    assert not s._cp_charge_started


@pytest.mark.asyncio
async def test_adapter_set_vehicle_binds_the_real_vda_state_provider():
    import copy
    from seer_client.bridge import install_into_adapter_main, _disable_jibot_only_runtime_sources
    install_into_adapter_main(SimpleNamespace())
    from adapter_jibot import Adapter
    from config.config import get_config
    from test_auto_charge import FakeClient
    config = copy.deepcopy(get_config())
    _disable_jibot_only_runtime_sources(config)
    adapter = Adapter(config=config)
    vehicle = FakeClient()
    vehicle._station = 'CONTROLLER_OTHER'
    adapter.state = SimpleNamespace(last_node_id='CP8', driving=False,
        agv_position=SimpleNamespace(x=1., y=2., theta=0., position_initialized=True, map_id='M'))
    adapter.set_vehicle(vehicle)
    assert location(vehicle)['last_node_id'] == 'CP8'
    assert point_match(vehicle, 'CP8')[0]


@pytest.mark.asyncio
async def test_alarm_auto_failure_does_not_rearm_the_old_verified_camera_charge(monkeypatch):
    c, s, charger = setup(monkeypatch, manual=True)
    s._auto_cycle_active = s._dock_charge_verified = True
    s.note_navigation_departure('LM8')
    c._controller_alarms = {'errors': [{'code': 52204, 'desc': 'manual -3'}]}
    c._controller_alarms_at = time.monotonic()
    monkeypatch.setattr(s, '_request_automatic_charger_mode', AsyncMock(side_effect=RuntimeError('AUTO unavailable')))
    await s.tick()
    assert not s._dock_charge_verified
    assert not s._auto_cycle_active
    assert not s._cp_charge_started
    assert s._charge_do_state is False


def test_vda_coordinates_can_confirm_point_without_last_node_label(monkeypatch):
    c, s, charger = setup(monkeypatch)
    c._vda_node = ''
    c._station = 'CONTROLLER_OTHER'
    assert point_match(c, 'CP1')[0]
    c._x = 4.
    assert not point_match(c, 'CP1')[0]


@pytest.mark.asyncio
async def test_auto_is_reconfirmed_after_camera_pass_before_do2_is_enabled(monkeypatch):
    import seer_client.charger_app_manual as app
    import seer_client.webui as web
    v = Vehicle()
    v._station = v._vda_node = 'LM1'
    v._battery_known, v._battery, v._task_status = True, 20., 4
    v.robot_ip = '192.0.2.40'
    v.is_connected = lambda: True
    charger = Charger(manual=False)
    monkeypatch.setattr(app, 'read_charger_app_status', charger.read)
    monkeypatch.setattr(app, 'send_charger_control', charger.send)
    monkeypatch.setattr(web, 'read_charger_app_status', charger.read)
    monkeypatch.setattr(web, 'send_charger_control', charger.send)
    monkeypatch.setattr(web.time, 'sleep', lambda _: None)
    s = SeerAutoChargeService(v, AutoChargeConfig(enabled=True, mode='dock_charge', charger_ip='192.0.2.41'))
    v.auto_charge = s
    s.start = lambda: None

    async def camera(*args, **kwargs):
        charger.manual = True  # changed while the camera approach was running
        return SimpleNamespace(success=True)

    original_set_do = v.io.set_do

    async def assert_auto_before_on(pin, on):
        if pin == 2 and on:
            assert not charger.manual
        await original_set_do(pin, on)

    v.io.set_do = assert_auto_before_on
    await run_dock_charge(v, dock_mode='marker_charge_creep', dock_runner=camera,
                          before_charge_enable=s._prepare_camera_charge_enable)
    assert charger.calls == ['stop_charge', 'automatic_mode', 'stop_charge', 'manual_mode', 'start_charge']
    assert v._dock_charge_status['state'] == 'success'


def test_partial_warning_response_does_not_fabricate_a_52204_error_clear():
    from seer_client.client import SeerClient
    from seer_client.protocol import ApiNumber
    c = SeerClient('192.0.2.40', ports=())
    error = {'code': 52204, 'desc': 'manual -3'}
    c.status_service.apply(ApiNumber.STATUS_ALARM, {'errors': [error], 'warnings': []})
    c.status_service.apply(ApiNumber.STATUS_ALL1, {'warnings': []})
    assert c._controller_alarms['errors'] == [error]
    c.status_service.apply(ApiNumber.STATUS_ALARM, {'errors': []})
    assert c._controller_alarms['errors'] == []
