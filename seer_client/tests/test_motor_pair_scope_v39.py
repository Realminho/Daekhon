"""Motor/Motor1 are one configured drive pair despite staggered fault frames."""
import asyncio
import pytest
from test_motor_recovery_v20 import make_client,alarm


@pytest.mark.asyncio
@pytest.mark.parametrize('first',['Motor','Motor1'])
@pytest.mark.parametrize('arrives',['RECOVERY_DELAY','PULSE_PRECHECK','SOFT_ESTOP_HOLD','PULSE_VERIFY'])
async def test_second_drive_motor_2000_never_causes_scope_changed(monkeypatch,first,arrives):
    c,w=make_client(monkeypatch)
    w.alarms=alarm(first+'-0x2000');c.status_service.apply(1050,w.alarms)
    publish=c.motor_recovery._publish;fired=False
    def second(state,message,**kw):
        nonlocal fired
        publish(state,message,**kw)
        if state==arrives and not fired:
            fired=True;w.alarms=alarm('Motor-0x2000,Motor1-0x2000')
            c.status_service.apply(1050,w.alarms)
    c.motor_recovery._publish=second
    c.motor_recovery.observe();task=c.motor_recovery.task;await task
    result=c._motor_recovery_status
    assert result['state']=='RECOVERED',result
    assert result['initial_fault_motors']==[first]
    assert result['recovery_scope_motors']==['Motor','Motor1']
    assert c.motor_recovery._owned_names==('Motor','Motor1') and c.motor_recovery.task is task
    assert [b['status'] for api,b in w.sent if api==6004]==([True,False]*2 if arrives=='PULSE_VERIFY' else [True,False])
    assert not any(api in {4151,6201,2010} for api,_ in w.sent)


@pytest.mark.asyncio
async def test_second_motor_error_in_1040_can_precede_its_1050_description(monkeypatch):
    c,w=make_client(monkeypatch)
    w.alarms=alarm('Motor-0x2000');c.status_service.apply(1050,w.alarms)
    request=w.request
    async def motor_first(api,body,**kw):
        reply=await request(api,body,**kw)
        if int(api)==1040 and not any(a==6004 and b['status'] is False for a,b in w.sent):
            for row in reply['motor_info']:
                if row['motor_name']=='Motor1':row.update(err=True,error_code=0x2000)
        return reply
    w.request=motor_first
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert [b['status'] for a,b in w.sent if a==6004]==[True,False]


@pytest.mark.asyncio
@pytest.mark.parametrize('second',['Motor1-0x2001','Motor1-0x3000','OtherDrive-0x2000'])
async def test_different_bits_or_motor_outside_the_pair_still_prevent_pulse(monkeypatch,second):
    c,w=make_client(monkeypatch)
    if second.startswith('OtherDrive'):
        c._walk_motor_names=('Motor','Motor1','OtherDrive')
    w.alarms=alarm('Motor-0x2000');c.status_service.apply(1050,w.alarms)
    publish=c.motor_recovery._publish
    def new_fault(state,message,**kw):
        publish(state,message,**kw)
        if state=='RECOVERY_DELAY':w.alarms=alarm('Motor-0x2000,'+second)
    c.motor_recovery._publish=new_fault
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='FAILED'
    assert not any(a==6004 for a,_ in w.sent)
    if second.startswith('OtherDrive'):
        assert c._motor_recovery_status['scope_check']['unexpected_motors']==['OtherDrive']
        assert "['Motor', 'Motor1']" in c._motor_recovery_status['message']


@pytest.mark.asyncio
async def test_unconfigured_motor1_is_not_invented_in_a_single_motor_model(monkeypatch):
    c,w=make_client(monkeypatch);c._walk_motor_names=('Motor',)
    w.alarms=alarm('Motor-0x2000');c.status_service.apply(1050,w.alarms)
    c.motor_recovery.observe();await c.motor_recovery.task
    assert c._motor_recovery_status['state']=='RECOVERED'
    assert c.motor_recovery._owned_names==('Motor',)
    assert all(b['motor_names']==['Motor'] for a,b in w.sent if a==1040)


@pytest.mark.asyncio
async def test_manual_single_alarm_uses_the_same_pair(monkeypatch):
    c,w=make_client(monkeypatch);c.motor_recovery.enabled=False
    w.alarms=alarm('Motor1-0x2000')
    result=await c.motor_recovery.recover_now()
    assert result['state']=='RECOVERED' and result['source']=='manual'
    assert result['initial_fault_motors']==['Motor1'] and result['recovery_scope_motors']==['Motor','Motor1']


def test_ui_explains_pair_and_does_not_change_the_requested_timers(tmp_path):
    from seer_client.motor_recovery_ui import render_panel
    from seer_client.motor_soft_pulse import INITIAL_DELAY_S,HOLD_S,VERIFY_S,ATTEMPTS
    html=render_panel(key='seer:R1',runtime=tmp_path,robot_ip='offline',csrf='test',status={})
    assert '같은 복구 그룹' in html and '시간차' in html
    assert (INITIAL_DELAY_S,HOLD_S,VERIFY_S,ATTEMPTS)==(5.,5.,15.,3)
