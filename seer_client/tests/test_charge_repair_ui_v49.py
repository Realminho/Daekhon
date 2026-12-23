"""Completed maintenance cannot masquerade as a live docking interlock."""
from types import SimpleNamespace
import pytest
from test_post_charge_dz_ui_v14 import ui
from test_post_charge_speed_ui_v13 import Handler
from test_mode3_manual_stop_v17 import controller_state
import seer_client.webui as module


@pytest.mark.parametrize('state',['success','cancelled','running'])
def test_idle_charge_cycle_routes_manual_start_through_adapter(monkeypatch,ui,state):
    _,web=ui
    controller_state(monkeypatch,web,dict(auto_charge_cycle_active=True,auto_charge_work_active=False,
        task_status=4,dock_charge=dict(state=state),dock_soc_policy=dict(completed=True)))
    monkeypatch.setattr(web,'_monitor_snapshot',lambda key:SimpleNamespace(connection_state='ONLINE'))
    monkeypatch.setattr(module,'_charger_do_feedback',lambda *a:dict(known=True,state=True))
    monkeypatch.setattr(module,'_charger_start_via_adapter',lambda *a:(True,'accepted','repair-1'))
    monkeypatch.setattr(module,'_charger_execute_sequence',lambda *a,**kw:pytest.fail('manual TCP must not race the Adapter keeper'))
    handler=Handler('/seer/charger/manual')
    web._dispatch_post(handler,dict(csrf_token=web._csrf,key='seer:R1',action='start_charge',safety_confirmed='true'))
    code,result=handler.response
    assert code==202 and result['pending'] and result['action_id']=='repair-1'
    assert result['verified'] is False and result['acknowledged'] is False


def test_live_owner_still_blocks_manual_start(monkeypatch,ui):
    _,web=ui
    controller_state(monkeypatch,web,dict(auto_charge_cycle_active=True,auto_charge_work_active=True,
        task_status=4,dock_charge=dict(state='running')))
    monkeypatch.setattr(web,'_monitor_snapshot',lambda key:SimpleNamespace(connection_state='ONLINE'))
    monkeypatch.setattr(module,'_charger_do_feedback',lambda *a:dict(known=True,state=True))
    monkeypatch.setattr(module,'_charger_start_via_adapter',lambda *a:pytest.fail('real owner must not be interrupted'))
    handler=Handler('/seer/charger/manual')
    web._dispatch_post(handler,dict(csrf_token=web._csrf,key='seer:R1',action='start_charge',safety_confirmed='true'))
    assert handler.response[0]==409 and '작업 실행 중' in handler.response[1]['error']


@pytest.mark.parametrize('terminal',['FINISHED','FAILED'])
def test_adapter_result_resolves_manual_pending_without_claiming_physical_charge(monkeypatch,terminal):
    item=dict(pending=True,response_stage='CHARGE_START_REQUESTED',action_id='repair-17',verified=False,message='전달 대기')
    monkeypatch.setitem(module._SEER_CHARGER_MANUAL_LAST,'test-repair',item)
    snapshot=SimpleNamespace(instant_action_states=[dict(actionId='unrelated',actionStatus='FINISHED',resultDescription='무관'),
        dict(actionId='repair-17',actionStatus=terminal,resultDescription='AMR 충전 확인 대기')])
    message=module._charger_manual_last_message('test-repair',snapshot)
    assert 'AMR 충전 확인 대기' in message and '무관' not in message
    assert module._SEER_CHARGER_MANUAL_LAST['test-repair']['pending'] is False
    assert module._SEER_CHARGER_MANUAL_LAST['test-repair']['verified'] is False
