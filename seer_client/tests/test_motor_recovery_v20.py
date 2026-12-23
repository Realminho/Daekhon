"""Exercise actual client routing against an offline SRC wire, never hardware."""
import asyncio
import copy
import json
import time
from types import SimpleNamespace

import pytest

from seer_client.client import SeerClient
from seer_client.motor_recovery import MotorRecoveryError, fault_motors, walk_motor_names
from seer_client.protocol import ApiNumber, ApiPort




def alarm(message='Motor-0x2000,Motor1-0x2000'):
    return {'ret_code': 0, 'errors': [{'code': 52135, 'desc': message}], 'fatals': [], 'warnings': []}


class Wire:
    def __init__(self):
        self.alarms = alarm()
        self.safety = {'ret_code': 0, 'emergency': False, 'driver_emc': False, 'soft_emc': False}
        self.speed = {'ret_code': 0, 'vx': 0., 'vy': 0., 'w': 0.}
        self.sent = []
        self.enabled = {}
        self.sticky = False
        self.ack = {'ret_code': 0}
        self.off_event = None
        self.off_release = None
        self.queue_event = None
        self.queue_release = None

    async def request(self, api, body, *, timeout=None, before_send=None):
        api = int(api)
        if self.queue_event is not None and api in (2010, 3051):
            self.queue_event.set()
            await self.queue_release.wait()
        if before_send:
            veto = before_send()
            if veto is not None:
                return veto
        self.sent.append((api, dict(body)))
        if api == 1050:
            return copy.deepcopy(self.alarms)
        if api == 1012:
            return dict(self.safety)
        if api == 1005:
            return dict(self.speed)
        if api == 1100:
            return {'task_status': 0, 'target_id': '', 'blocked': False}
        if api == 1040:
            return {'ret_code':0,'motor_info':[dict(motor_name=name,
                emc=self.enabled.get(name,True) is False,err=(name+'-0x2000') in str(self.alarms['errors']),
                error_code=8192 if (name+'-0x2000') in str(self.alarms['errors']) else 0,speed=0.)
                for name in body['motor_names']]}
        if api == 6004:
            self.safety['soft_emc']=body['status']
            if body['status']:
                self.enabled={'Motor':False,'Motor1':False}
            elif not self.sticky:
                self.enabled={'Motor':True,'Motor1':True};self.alarms['errors']=[]
            self.safety['driver_emc']=any(value is False for value in self.enabled.values())
            return {'ret_code':0}
        if api == 6201:
            if not isinstance(self.ack, dict) or type(self.ack.get('ret_code')) is not int or self.ack['ret_code'] != 0:
                return self.ack
            self.enabled[body['motor_name']] = body['enable']
            if not body['enable'] and self.off_event is not None:
                self.off_event.set()
                await self.off_release.wait()
            expected = {name for name in ('Motor', 'Motor1') if name + '-' in str(self.alarms)}
            if body['enable'] and not self.sticky and all(self.enabled.get(name) for name in expected):
                self.alarms['errors'] = []
        return {'ret_code': 0}


def make_client(monkeypatch):
    monkeypatch.setenv('SEER_MOTOR_52135_RECOVERY', '1')
    import seer_client.motor_soft_pulse as pulse
    monkeypatch.setattr(pulse,'INITIAL_DELAY_S',.003)
    monkeypatch.setattr(pulse,'HOLD_S',.01)
    monkeypatch.setattr(pulse,'VERIFY_S',.06)
    monkeypatch.setattr(pulse,'POLL_S',.003)
    client = SeerClient('192.0.2.40', motor_names=('Motor', 'Motor1'))
    wire = Wire()
    client._ports = {port: wire for port in (ApiPort.STATE, ApiPort.CONTROL, ApiPort.TASK, ApiPort.OTHER, ApiPort.CONFIG)}
    client.status_service.apply(ApiNumber.STATUS_ALARM, wire.alarms)
    return client, wire


def motor_writes(wire):
    return [body for api, body in wire.sent if api == 6201]


async def first_failure_then_operator_stop(client):
    """Inspect one failed cycle without awaiting an unlimited recovery forever."""
    failed=asyncio.Event()
    first={}
    publish=client.motor_recovery._publish
    def track(state,message,**kw):
        publish(state,message,**kw)
        if state=='ATTEMPT_FAILED' and not first:
            first.update(copy.deepcopy(client._motor_recovery_status['failure']))
            failed.set()
    client.motor_recovery._publish=track
    async def stop():
        await failed.wait()
        await client.send_command('stop')
    watcher=asyncio.create_task(stop())
    client.motor_recovery.observe()
    try:
        await asyncio.wait_for(asyncio.gather(client.motor_recovery.task,watcher),4.)
    finally:
        if not watcher.done():watcher.cancel()
    return first






@pytest.mark.parametrize('payload', [
    alarm('Motor-0x2001'), alarm('motor1-0x2000'), alarm('Jack-0x2000'),
    alarm('motor fault without exact details'),
    alarm('Motor-0x2000, unknown 0x3000'), alarm('Drive-Motor-0x2000'),
    dict(alarm(), errors=[{'code': 52135, 'desc': 'Motor-0x2000'}, {'code': 52204}]),
    dict(alarm(), fatals=[{'code': 50001}]), {'errors': alarm()['errors']},
])
def test_unrelated_codes_unknown_names_and_incomplete_alarms_never_enable(payload):
    with pytest.raises(MotorRecoveryError):
        fault_motors(payload, ('Motor', 'Motor1'))


@pytest.mark.parametrize('entry', [
    {'52135': 'Motor-0x2000'}, {'error_code': '52135', 'message': 'Motor-0x2000'},
])
def test_controller_alarm_shapes_preserve_exact_vendor_motor_name(entry):
    assert fault_motors({'errors': [entry], 'fatals': []}, ('Motor',)) == ('Motor',)


@pytest.mark.asyncio
@pytest.mark.parametrize('key', ['emergency', 'soft_emc'])
async def test_existing_emergency_is_never_released_or_motor_enabled(monkeypatch, key):
    c, wire = make_client(monkeypatch)
    wire.safety[key] = True
    c.motor_recovery.observe()
    await c.motor_recovery.task
    assert not motor_writes(wire)
    if key=='soft_emc':
        assert c._motor_recovery_status['state']=='RECOVERED'
        assert [(a,b) for a,b in wire.sent if a==6004]==[(6004,{'status':False})]
        assert wire.safety[key] is False
    else:
        assert c._motor_recovery_status['state']=='FAILED'
        assert not any(api==6004 for api,_ in wire.sent) and wire.safety[key] is True


@pytest.mark.asyncio
@pytest.mark.parametrize('speed', [{'vx': .02, 'vy': 0., 'w': 0.}, {'vx': 0., 'vy': 0.},
                                   {'vx': 0., 'vy': 0., 'w': float('nan')}])
async def test_moving_or_invalid_native_feedback_refuses_motor_reset(monkeypatch, speed):
    c, wire = make_client(monkeypatch)
    wire.speed = dict(ret_code=0, **speed)
    c.motor_recovery.observe()
    await c.motor_recovery.task
    assert c._motor_recovery_status['state'] == 'FAILED'
    assert not motor_writes(wire)








@pytest.mark.asyncio
@pytest.mark.parametrize('command,body', [('motion', {'vx': .005}), ('goto_station', {'id': 'LM6'})])
async def test_a_previously_queued_positive_command_is_vetoed_at_wire_boundary(monkeypatch, command, body):
    c, wire = make_client(monkeypatch)
    c.status_service.apply(1050, dict(alarm(), errors=[]))
    wire.queue_event, wire.queue_release = asyncio.Event(), asyncio.Event()
    task = asyncio.create_task(c.send_command(command, **body))
    await asyncio.wait_for(wire.queue_event.wait(), 1.)
    c.status_service.apply(1050, alarm())
    wire.queue_release.set()
    with pytest.raises(RuntimeError, match='MOTOR_RECOVERY_HOLD'):
        await task
    assert not any(api in (2010, 3051) for api, _ in wire.sent)


@pytest.mark.asyncio
async def test_polling_without_charger_still_queries_motor_alarms_and_schedules_recovery(monkeypatch):
    c, wire = make_client(monkeypatch)
    c._robot_model_loaded = True
    await c._poll_once()
    assert any(api == 1050 for api, _ in wire.sent)
    assert c.motor_recovery.active
    await c.motor_recovery.task
    assert c._motor_recovery_status['state'] == 'RECOVERED'


@pytest.mark.asyncio
async def test_stale_or_disabled_observation_cannot_start_recovery(monkeypatch):
    c, wire = make_client(monkeypatch)
    c._motor_alarm_sample_at = time.monotonic() - 20.
    c.motor_recovery.observe()
    assert c.motor_recovery.task is None and not wire.sent
    c._motor_alarm_sample_at = time.monotonic()
    c.motor_recovery.enabled = False
    c.motor_recovery.observe()
    assert c.motor_recovery.task is None


def test_malformed_alarm_groups_cannot_clear_known_fault_or_refresh_complete_sample(monkeypatch):
    c, _wire = make_client(monkeypatch)
    sample_at = c._motor_alarm_sample_at
    c.status_service.apply(1050, {'errors': None, 'fatals': None, 'warnings': []})
    assert c._motor_fault_present
    assert c._controller_alarms['errors'][0]['code'] == 52135
    assert c._motor_alarm_sample_at == sample_at
    assert c._robot_safety['motor_error']




def test_model_resolution_only_includes_enabled_walk_motors():
    def device(name, function='walk', enabled=True):
        return {'name': name, 'isEnabled': enabled, 'deviceParams': [
            {'key': 'func', 'comboParam': {'childKey': function}}]}
    model = {'deviceTypes': [{'name': 'motor', 'devices': [
        device('Motor'), device('Motor1'), device('Jack', 'jack'), device('Spare', enabled=False)]}]}
    assert walk_motor_names(model) == ('Motor', 'Motor1')
    assert walk_motor_names({'model': model}) == ('Motor', 'Motor1')


@pytest.mark.asyncio
async def test_existing_camera_session_exits_on_recovery_epoch_and_sends_stop(monkeypatch, tmp_path):
    import seer_client.docking_action as runtime
    from test_mode3_near_live_v18 import _run_near_live
    original = runtime.run_camera_docking

    async def trigger(vehicle, **kwargs):
        async def bump():
            await asyncio.sleep(.25)
            vehicle._motor_recovery_epoch = int(getattr(vehicle, '_motor_recovery_epoch', 0)) + 1
        task = asyncio.create_task(bump())
        try:
            return await original(vehicle, **kwargs)
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    monkeypatch.setattr(runtime, 'run_camera_docking', trigger)
    result, commands, telemetry, lifecycle = await _run_near_live(monkeypatch, tmp_path, [(0., 8.)] * 80)
    assert not result.success and 'MOTOR_RECOVERY_STOP' in result.message
    events = [kind for kind, _ in lifecycle]
    assert 'stop' in events
    assert max(i for i, kind in enumerate(events) if kind == 'stop') > max(
        i for i, kind in enumerate(events) if kind == 'drive')






@pytest.mark.asyncio
async def test_emergency_and_nonfinite_feedback_remain_readable_json(monkeypatch):
    c, wire = make_client(monkeypatch)
    wire.safety.pop('soft_emc')
    c.motor_recovery.observe()
    await c.motor_recovery.task
    assert 'soft_emc' in c._motor_recovery_status['failure']['reason']
    assert '미수신' in c._motor_recovery_status['failure']['reason']
    c2, wire2 = make_client(monkeypatch)
    wire2.speed['w'] = float('nan')
    c2.motor_recovery.observe()
    await c2.motor_recovery.task
    text = json.dumps(c2._motor_recovery_status, allow_nan=False, ensure_ascii=False)
    assert 'nan' in text and 'API1005 실제 정지 미확인' in text






def test_fault_rearms_only_after_stable_clear_and_cooldown(monkeypatch):
    c, wire = make_client(monkeypatch)
    c.motor_recovery.attempted = True
    c.motor_recovery.last_attempt = time.monotonic()
    c.status_service.apply(1050, dict(alarm(), errors=[]))
    c.motor_recovery.clear_since = time.monotonic() - 11.
    c.motor_recovery.observe()
    assert c.motor_recovery.attempted is False
    c.status_service.apply(1050, alarm())
    c.motor_recovery.observe()
    assert c.motor_recovery.task is None  # Still in 120-second cooldown.


@pytest.mark.asyncio
@pytest.mark.parametrize('operator_stop', [False, True])
async def test_stop_during_stopping_distinguishes_old_action_cleanup_from_operator(monkeypatch, operator_stop):
    from seer_client.motor_recovery import motor_motion_action
    c, wire = make_client(monkeypatch)
    request = wire.request
    at_safety, release = asyncio.Event(), asyncio.Event()
    async def delay_safety(api, body, **kw):
        if int(api) == 1012:
            at_safety.set()
            await release.wait()
        return await request(api, body, **kw)
    wire.request = delay_safety
    @motor_motion_action
    async def old_action(vehicle):
        await vehicle.send_command('stop')
    c.motor_recovery.observe()
    await asyncio.wait_for(at_safety.wait(), 1.)
    await old_action(c)
    assert not c.motor_recovery.abort_requested
    if operator_stop:
        await c.send_command('stop')
        assert c.motor_recovery.abort_requested
    release.set()
    await c.motor_recovery.task
    assert c._motor_recovery_status['state'] == ('FAILED' if operator_stop else 'RECOVERED')
    assert any(api==6004 and body['status'] for api,body in wire.sent) is not operator_stop


def test_ui_renders_failed_stage_raw_rejection_and_live_status(tmp_path):
    from seer_client.motor_recovery_ui import render_panel, SCRIPT
    status = {'state':'FAILED','message':'모터 요청 거절 <driver>',
        'failure':{'stage':'ENABLING','last_operation':{'api':6201,
        'request':{'motor_name':'Motor1','enable':True},
        'response':{'ret_code':7,'err_msg':'<script>fault</script>'}}}}
    html=render_panel(key='seer:R1',runtime=tmp_path,robot_ip='127.0.0.1',csrf='test',
        status={'motor_fault_recovery':status})
    assert '모터 오류 해제 + 활성화' in html and '실패 이유' in html
    assert 'data-motor-details' in html and 'ENABLING' in html and 'Motor1' in html
    assert '<script>fault</script>' not in html and '&lt;script&gt;fault&lt;/script&gt;' in html
    assert "JSON.stringify(s,null,2)" in SCRIPT and '/seer/motor-recovery/status' in SCRIPT
