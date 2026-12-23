from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from test_low_soc_sql_v44 import DONE, build
from test_cp_auto_charge_policy import Charger
from test_mode3_manual_stop_v17 import controller_state
from test_post_charge_dz_ui_v14 import ui
from test_post_charge_speed_ui_v13 import Handler


def at_cp(monkeypatch, point='LM1', *, soc=85., emc=False, manual=True, enabled=True):
    vehicle, service, charger = build(monkeypatch, point=point, soc=soc, enabled=enabled)
    service.config = replace(service.config,low_soc=85.,high_soc=91.)
    charger.manual = manual
    vehicle._physical_emergency = vehicle._emergency = emc
    vehicle._driver_emergency = vehicle._soft_emergency = False
    vehicle.get_emergency_state = AsyncMock(return_value=dict(
        ret_code=0,emergency=emc,driver_emc=False,soft_emc=False))
    dock = AsyncMock(return_value=DONE)
    monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',dock)
    return vehicle,service,charger,dock


@pytest.mark.asyncio
@pytest.mark.parametrize('manual',[True,False])
async def test_equal_low_at_lm1_starts_directly_without_auto_mode_or_dock(monkeypatch,manual):
    vehicle,service,charger,dock = at_cp(monkeypatch,manual=manual)
    await service.tick()
    assert charger.calls == (['start_charge'] if manual else ['stop_charge','manual_mode','start_charge'])
    assert (2,True) in vehicle.io.calls
    assert not vehicle.navigation.calls and not dock.await_count


@pytest.mark.asyncio
async def test_physical_emc_at_exact_lm1_can_start_with_existing_do2_on(monkeypatch):
    vehicle,service,charger,dock = at_cp(monkeypatch,emc=True)
    await vehicle.io.set_do(2,True)
    vehicle.io.calls.clear()
    await service.tick()
    assert charger.calls == ['start_charge']
    assert vehicle._physical_emergency and vehicle._emergency
    assert not vehicle.io.calls and not vehicle.navigation.calls and not dock.await_count
    assert vehicle.get_emergency_state.await_count == 2
    assert service._cp_charge_started
    vehicle._battery=91.
    await service.tick()
    assert charger.calls[-2:] == ['stop_charge','automatic_mode']


@pytest.mark.asyncio
async def test_physical_emc_at_lm1_reports_controller_keeping_do2_off(monkeypatch):
    vehicle,service,charger,dock = at_cp(monkeypatch,emc=True)
    await vehicle.io.set_do(2,False)
    vehicle.io.calls.clear()
    monkeypatch.setattr('seer_client.verified_charge_keep.EMC_DO2_CONFIRM_S',.02)
    original=vehicle.io.set_do
    async def gated(channel,status):
        if channel==2 and status and vehicle._physical_emergency:
            vehicle.io.calls.append((channel,status))
            return {'ret_code':0}
        return await original(channel,status)
    vehicle.io.set_do=gated
    await service.tick()
    assert not charger.calls and vehicle.io.calls==[(2,True)]
    assert not vehicle.navigation.calls and not dock.await_count
    assert not service.auto_cycle_active
    reason = 'DO2 ON 요청 후 실제 DO2 OFF · 충전기 START 미전송'
    assert reason in service.decision_reason
    assert any(reason in event['detail'].get('message','') for event in service._charge_summary_events)
    vehicle._physical_emergency = vehicle._emergency = False
    await service.tick()
    assert charger.calls == ['start_charge'] and (2,True) in vehicle.io.calls


@pytest.mark.asyncio
async def test_emc_do2_drop_before_start_is_not_reenabled(monkeypatch):
    vehicle,service,charger,dock = at_cp(monkeypatch,emc=True)
    vehicle.io.query = AsyncMock(side_effect=[
        {'DO':[{'id':2,'status':True}]},{'DO':[{'id':2,'status':False}]},
    ])
    await service.tick()
    assert 'START 직전 실제 DO2 OFF' in service.decision_reason
    assert not charger.calls and not vehicle.io.calls and not dock.await_count


@pytest.mark.asyncio
@pytest.mark.parametrize('physical,driver,soft',[
    (False,False,True),(False,True,False),(False,True,True),(True,False,False),
    (True,False,True),(True,True,False),(True,True,True),
])
async def test_emc_at_lm1_starts_if_charge_do_can_be_confirmed(monkeypatch,physical,driver,soft):
    vehicle,service,charger,dock = at_cp(monkeypatch,emc=physical)
    vehicle._emergency = True
    vehicle._driver_emergency = driver
    vehicle._soft_emergency = soft
    vehicle.get_emergency_state.return_value = dict(ret_code=0,emergency=physical,driver_emc=driver,soft_emc=soft)
    await vehicle.io.set_do(2,False)
    vehicle.io.calls.clear()
    await service.tick()
    assert vehicle._soft_emergency is soft and vehicle._physical_emergency is physical
    assert charger.calls == ['start_charge'] and not dock.await_count and not vehicle.navigation.calls
    assert vehicle.io.calls == [(2,True)]
    vehicle._battery=91.
    await service.tick()
    assert (2,False) in vehicle.io.calls and 'stop_charge' in charger.calls
    assert vehicle._soft_emergency is soft and vehicle._physical_emergency is physical
    assert vehicle._driver_emergency is driver


@pytest.mark.asyncio
@pytest.mark.parametrize('scenario,reason',[
    ('motor','모터 오류가 남아 있습니다'),
    ('unknown_emc','EMC 실상태를 재확인'),
    ('moving','실제 정지를 확인하지 못했습니다'),
    ('blocked','컨트롤러 BLOCKED가 켜져'),
])
async def test_lm1_wait_has_the_specific_gate_reason(monkeypatch,scenario,reason):
    vehicle,service,charger,_=at_cp(monkeypatch)
    if scenario=='motor':
        vehicle._motor_fault_present=True
    elif scenario=='unknown_emc':
        vehicle._physical_emergency=vehicle._emergency=True
        vehicle._driver_emergency=None
    elif scenario=='moving':
        vehicle._vx=.05
    else:
        vehicle._blocked=True
    await service.tick()
    assert reason in service.decision_reason
    assert 'START 미전송' in service.decision_reason
    assert not charger.calls and (2,True) not in vehicle.io.calls
    if scenario == 'unknown_emc':
        assert any(event['detail'].get('state') == 'START_NOT_SENT' for event in service._charge_summary_events)


@pytest.mark.asyncio
@pytest.mark.parametrize('point',['LM6','LM5'])
async def test_physical_emc_away_from_dock_has_no_auto_charge_or_motion(monkeypatch,point):
    vehicle,service,charger,dock = at_cp(monkeypatch,point=point,emc=True)
    vehicle._driver_emergency=vehicle._soft_emergency=True
    await service.tick()
    assert not charger.calls and (2,True) not in vehicle.io.calls and not vehicle.navigation.calls and not dock.await_count


@pytest.mark.asyncio
@pytest.mark.parametrize('soc,enabled,expected',[(85.1,True,False),(85.,False,False)])
async def test_emc_start_still_requires_auto_on_and_low_threshold(monkeypatch,soc,enabled,expected):
    vehicle,service,charger,dock=at_cp(monkeypatch,emc=True,soc=soc,enabled=enabled)
    await vehicle.io.set_do(2,True)
    await service.tick()
    assert ('start_charge' in charger.calls) is expected
    assert not dock.await_count


@pytest.mark.asyncio
async def test_no_emc_dock_or_move_from_lm6_and_other_point(monkeypatch):
    for point in ('LM6','LM5'):
        vehicle,service,charger,dock=at_cp(monkeypatch,point=point)
        await service.tick()
        await service._dock_charge_task
        assert dock.await_count==1
        assert dock.call_args.kwargs['landmark']=='LM6'
        assert dock.call_args.kwargs['arrival_check_mode']=='vda'
        assert 'start_charge' not in charger.calls


@pytest.mark.parametrize(('current','work_active','response'),[(0.,False,200),(2.,False,409),(0.,True,409)])
def test_manual_mode_button_when_auto_cycle_waiting_requires_stopped_output(monkeypatch,ui,current,work_active,response):
    from seer_client import webui
    _,web=ui
    controller_state(monkeypatch,web,dict(auto_charge_cycle_active=True,auto_charge_work_active=work_active,
        task_status=4,charging=False,dock_charge=dict(state='idle')))
    monkeypatch.setattr(web,'_monitor_snapshot',lambda key:SimpleNamespace(connection_state='ONLINE'))
    charger=Charger(manual=False,current=current)
    monkeypatch.setattr(webui,'read_charger_app_status',charger.read)

    def send(*args,**kwargs):
        return dict(charger.send(*args,**kwargs),sent=True)

    monkeypatch.setattr(webui,'send_charger_control',send)
    handler=Handler('/seer/charger/manual')
    web._dispatch_post(handler,dict(csrf_token=web._csrf,key='seer:R1',action='manual_mode',safety_confirmed='true'))
    assert handler.response[0] == response
    assert charger.calls == (['manual_mode'] if response==200 else [])
    if current:
        assert handler.response[1]['block_code']=='MANUAL_MODE_OUTPUT_NOT_STOPPED'
