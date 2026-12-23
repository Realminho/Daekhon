"""Offline motor recovery: fast alarm dispatch, output ownership and real IO."""
import asyncio
import copy
import time
import pytest

from test_motor_driver_emc_v29 import driver_case
from test_motor_recovery_v20 import alarm, motor_writes
from seer_client.motor_recovery_outputs import read_outputs


def io_case(monkeypatch, values, *, drop=True, stuck=False):
    c, w = driver_case(monkeypatch, fault=True)
    c.is_connected=lambda:True # The offline wire represents a live controller.
    c.status_service.apply(1007,dict(ret_code=0,battery_level=.65,charging=bool(c._charging)))
    actual = dict(values)
    # A real healthy status observation before the incident, not a desired DO.
    c.status_service.apply(1100, dict(errors=[], fatals=[], warnings=[], emergency=False,
        driver_emc=False, soft_emc=False, DO=[dict(id=k, status=v, valid=True) for k,v in values.items()]))
    c.status_service.apply(1050, w.alarms)
    c.status_service.apply(1012, w.safety)
    request = w.request
    async def wire(api, body, **kw):
        api = int(api)
        if api==1007:
            if hasattr(w,'battery_payload'):return dict(w.battery_payload)
            level=c._battery if c._battery_known else 65.
            return dict(ret_code=0,battery_level=level/100.,charging=bool(c._charging))
        if api in (1013, 6001):
            before = kw.get('before_send')
            veto = before() if before else None
            if veto is not None:
                return veto
            w.sent.append((api, dict(body)))
            if api == 1013:
                return dict(ret_code=0, DO=[dict(id=k, status=v, valid=True) for k,v in actual.items()])
            if not stuck:
                actual[body['id']] = body['status']
            return dict(ret_code=0)
        reply = await request(api, body, **kw)
        if drop and api==6004 and body['status'] is True:
            actual.update({2: False, 5: False})
        return reply
    w.request = wire
    return c, w, actual


@pytest.mark.asyncio
@pytest.mark.parametrize('do2,do5', [(True,True), (True,False), (False,True), (False,False)])
async def test_auto_motor_reset_restores_each_observed_output_without_turning_off_healthy_outputs(monkeypatch, do2, do5):
    expected = {2: do2, 5: do5}
    c, w, actual = io_case(monkeypatch, expected)
    c.motor_recovery.observe()
    await c.motor_recovery.task
    result = c._motor_recovery_status
    assert result['state'] == 'RECOVERED', result
    assert result['source'] == 'automatic' and result['safety_inputs']['driver_emc'] is False
    assert result['enable_feedback']['motor_enabled'] is True
    assert result['io_preservation']['state'] == 'VERIFIED'
    assert actual == expected
    assert [(b['id'], b['status']) for api,b in w.sent if api == 6001] == [(k,True) for k,v in expected.items() if v]
    assert not any(api in (6201,4151,2010,3051,3002) for api,_ in w.sent)
    assert c.auto_charge._charge_do_state is do2 and c.auto_charge._dock_signal_state is do5


@pytest.mark.asyncio
async def test_docking_error_cleanup_cannot_switch_off_do2_or_do5_during_recovery(monkeypatch):
    c, w, actual = io_case(monkeypatch, {2: True, 5: True}, drop=False)
    c._dock_charge_in_progress = True
    c._mode3_camera_motion_owned = True
    c.motor_recovery.observe()
    assert c._mode3_output_stop_requested
    for channel in (2, 5):
        reply = await c.io.set_do(channel, False)
        assert reply['ignored'] and reply['reason'] == 'MOTOR_RECOVERY_IO_HOLD'
    c._dock_charge_in_progress = c._mode3_camera_motion_owned = False
    await c.motor_recovery.task
    assert c._motor_recovery_status['state'] == 'RECOVERED'
    assert actual == {2: True, 5: True}
    assert not any(api == 6001 for api,_ in w.sent)
    assert c._motor_recovery_status['io_preservation']['ignored_changes'] == 2


@pytest.mark.asyncio
async def test_false_output_is_preserved_against_old_pending_on_too(monkeypatch):
    c, w, actual = io_case(monkeypatch, {2: False, 5: False}, drop=False)
    c.motor_recovery.observe()
    result = await c.send_command('set_do', id='5', status=1)
    assert result['ignored'] and result['retained_status'] is False
    await c.motor_recovery.task
    assert actual == {2: False, 5: False}
    assert not any(api == 6001 for api,_ in w.sent)


@pytest.mark.asyncio
async def test_error_status_with_do_off_does_not_replace_healthy_pre_fault_snapshot(monkeypatch):
    c, w, actual = io_case(monkeypatch, {2: True, 5: True})
    c.status_service.apply(1100, dict(w.alarms, driver_emc=True, emergency=False, soft_emc=False,
        DO=[dict(id=2,status=False),dict(id=5,status=False)]))
    c.motor_recovery.observe()
    await c.motor_recovery.task
    assert c._motor_recovery_status['state'] == 'RECOVERED'
    assert actual == {2: True, 5: True}


@pytest.mark.asyncio
async def test_operator_stop_releases_output_hold_and_prevents_any_automatic_reassert(monkeypatch):
    c, w, actual = io_case(monkeypatch, {2: True, 5: True}, drop=False)
    c.motor_recovery.observe()
    await c.send_command('stop')
    await c.io.set_do(2, False)
    await c.io.set_do(5, False)
    await c.motor_recovery.task
    assert c._motor_recovery_status['state'] == 'FAILED'
    assert actual == {2: False, 5: False}
    assert not any(api == 6001 and b['status'] is True for api,b in w.sent)


@pytest.mark.asyncio
@pytest.mark.parametrize('key', ['emergency', 'soft_emc'])
async def test_new_physical_or_software_stop_before_output_restore_blocks_on(monkeypatch, key):
    c, w, actual = io_case(monkeypatch, {2: True, 5: True})
    request = w.request
    async def stop_after_enable(api, body, **kw):
        reply = await request(api, body, **kw)
        if int(api)==6004 and body['status'] is False:
            w.safety[key] = True
        return reply
    w.request = stop_after_enable
    c.motor_recovery.observe()
    await c.motor_recovery.task
    assert c._motor_recovery_status['state'] == 'FAILED'
    assert actual == {2: False, 5: False}
    assert not any(api == 6001 for api,_ in w.sent)


@pytest.mark.asyncio
async def test_output_restore_failure_is_reported_without_disabling_recovered_motor_again(monkeypatch):
    c, w, actual = io_case(monkeypatch, {2: True, 5: True}, stuck=True)
    c.motor_recovery.observe()
    await c.motor_recovery.task
    result = c._motor_recovery_status
    assert result['state'] == 'FAILED' and 'DO2/DO5' in result['message']
    assert result['io_preservation']['state'] == 'UNCONFIRMED'
    assert not motor_writes(w) and not any(api==4151 for api,_ in w.sent)
    assert c._motor_recovery_hold


@pytest.mark.asyncio
async def test_pending_do_off_is_vetoed_again_at_wire_send(monkeypatch):
    c, w, actual = io_case(monkeypatch, {2: True, 5: True}, drop=False)
    request = w.request
    queued, release = asyncio.Event(), asyncio.Event()
    async def queue(api, body, **kw):
        if int(api) == 6001 and body['status'] is False:
            queued.set()
            await release.wait()
        return await request(api, body, **kw)
    w.request = queue
    off = asyncio.create_task(c.io.set_do(5,False))
    await queued.wait()
    c.motor_recovery.observe()
    release.set()
    assert (await off)['ignored']
    await c.motor_recovery.task
    assert actual == {2: True, 5: True}


@pytest.mark.asyncio
async def test_running_adapter_dispatches_at_alarm_observation_not_poll_tail(monkeypatch):
    c, w, actual = io_case(monkeypatch, {2: True, 5: True})
    c._running = True
    c.status_service.apply(1050,w.alarms)
    assert c.motor_recovery.active and c._motor_recovery_hold
    await c.motor_recovery.task
    assert c._motor_recovery_status['state'] == 'RECOVERED'
    assert actual == {2: True, 5: True}


@pytest.mark.asyncio
async def test_fast_monitor_detects_between_slow_main_polls_and_shuts_down(monkeypatch):
    c, w, actual = io_case(monkeypatch, {2: True, 5: True})
    c.status_service.apply(1050,dict(alarm(),errors=[]))
    c._running = True
    c.motor_recovery.start()
    async def done():
        while c._motor_recovery_status['state'] != 'RECOVERED':
            await asyncio.sleep(.01)
    try:
        await asyncio.wait_for(done(), 2.)
        assert c._motor_recovery_status['source'] == 'automatic'
        assert not c._driver_emergency
        assert actual == {2: True, 5: True}
    finally:
        await c.motor_recovery.close()
    assert c.motor_recovery._monitor_task is None


@pytest.mark.asyncio
async def test_fast_monitor_disabled_checkbox_sends_no_extra_alarm_query(monkeypatch):
    c, w, _ = io_case(monkeypatch,{2:True,5:True})
    c.motor_recovery.enabled = False
    c.motor_recovery.start()
    try:
        await asyncio.sleep(.3)
        assert not w.sent
    finally:
        await c.motor_recovery.close()


@pytest.mark.asyncio
async def test_two_motor_recovery_reduces_repeated_stop_queries_but_keeps_two_initial_samples(monkeypatch):
    from test_motor_recovery_v20 import make_client
    c, w = make_client(monkeypatch)
    c.motor_recovery.observe()
    await c.motor_recovery.task
    assert c._motor_recovery_status['state'] == 'RECOVERED'
    first = next(i for i,(api,_) in enumerate(w.sent) if api == 6004)
    assert sum(api == 1005 for api,_ in w.sent[:first]) >= 2
    assert sum(api == 1005 for api,_ in w.sent) >= 2
    assert c._motor_recovery_status['elapsed_ms'] >= 0


@pytest.mark.parametrize('raw', [
    [dict(id=2,status='false')], [dict(id=2,status=True,valid=False)],
    [dict(id=2,status=True),dict(id=2,status=False)], [dict(id=2,status=None)],
])
def test_invalid_or_duplicate_feedback_does_not_guess_output_state(raw):
    assert read_outputs({'DO':raw}) == {}


@pytest.mark.asyncio
@pytest.mark.parametrize('kind,retain', [('motor2000',True),('motor2001',False),
    ('physical-stop',False),('soft-stop',False),('blocked',False),('departure',False)])
async def test_real_dock_failure_cleanup_keeps_do2_only_for_exact_motor2000(monkeypatch,kind,retain):
    from test_mode3_manual_charge_v10 import context, run
    from seer_client.dock_charge import DockChargeError
    c, manager, charger = context(monkeypatch,manual=True)
    c._physical_emergency = c._soft_emergency = False
    async def fail(mm,speed,**kw):
        c._controller_alarms = alarm('Motor1-0x2001' if kind=='motor2001' else 'Motor1-0x2000')
        c._motor_fault_present = True
        if kind=='physical-stop':c._physical_emergency=True
        if kind=='soft-stop':c._soft_emergency=True
        if kind=='blocked':c._blocked=True
        if kind=='departure':manager._external_departure_override=True
        raise RuntimeError('MOTOR_RECOVERY_STOP: motor fault')
    c.move_straight_imu_mm=fail
    with pytest.raises(DockChargeError):
        await run(c)
    on = c.io.calls.index((2,True))
    assert ((2,False) not in c.io.calls[on+1:]) is retain
    assert bool(c._dock_charge_status.get('do2_retained_motor_0x2000')) is retain
    assert c._dock_charge_status['state']=='failed'


@pytest.mark.asyncio
async def test_motor_fault_serial_retains_do2_even_if_alarm_cleared_before_dock_cleanup(monkeypatch):
    from seer_client.motor_recovery_outputs import retain_failed_dock_do2
    c,w,_=io_case(monkeypatch,{2:True,5:True})
    token=(c.motor_recovery.fault_serial-1,c.motor_recovery.operator_stop_serial)
    c.status_service.apply(1050,dict(alarm(),errors=[]))
    assert retain_failed_dock_do2(c,token)
    c.motor_recovery.external_stop()
    assert not retain_failed_dock_do2(c,token)
