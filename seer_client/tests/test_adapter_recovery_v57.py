import json
import threading
import time
from types import SimpleNamespace

import pytest

from seer_client import webui
from seer_client.charge_watch_log import check_start_feedback, note_amr, note_do2, note_start_exchange, observe_waiting
from test_cp_auto_charge_policy import setup


class Child:
    def __init__(self,pid,events):
        self.pid=pid
        self.returncode=None
        self.events=events

    def poll(self):
        return self.returncode

    def terminate(self):
        self.events.append(('stop',self.pid))
        self.returncode=0

    def wait(self,timeout):
        return self.returncode


@pytest.fixture
def managed(monkeypatch,tmp_path):
    state=SimpleNamespace(now=10.)
    events=[]
    clock=SimpleNamespace(monotonic=lambda:state.now,time=lambda:1000.+state.now,strftime=time.strftime)
    monkeypatch.setattr(webui,'time',clock)

    def spawn(*a,**kw):
        child=Child(len(events)+1,events)
        events.append(('start',child.pid))
        return child

    monkeypatch.setattr(webui.subprocess,'Popen',spawn)
    controller=webui.SeerProcessController(lambda:['fake-adapter'],workdir=tmp_path,log_path=tmp_path/'adapter.log',
        ipc_root=tmp_path,control_host='127.0.0.1',control_port=49123)
    return controller,state,events


def test_offline_restarts_service_and_requires_new_online_stamp(managed,tmp_path):
    controller,clock,events=managed
    assert controller.start()[0]
    offline=SimpleNamespace(connection_state='OFFLINE',state_ts=1011.)
    clock.now=40.
    controller.recover_offline(offline)
    assert events==[('start',1)]
    clock.now=53.
    controller.recover_offline(offline)
    assert events==[('start',1),('stop',1),('start',3)]
    assert controller.recovery_status['state']=='WAIT_ONLINE'
    stale=SimpleNamespace(connection_state='ONLINE',state_ts=1052.)
    controller.recover_offline(stale)
    assert controller.recovery_status['state']=='WAIT_ONLINE'
    clock.now=55.
    controller.recover_offline(SimpleNamespace(connection_state='ONLINE',state_ts=1055.))
    assert controller.recovery_status['state']=='RECOVERED'
    rows=[json.loads(line) for line in (tmp_path/'adapter-recovery.jsonl').read_text(encoding='utf8').splitlines()]
    assert [row['state'] for row in rows]==['OFFLINE_CHECK','RESTARTING','WAIT_ONLINE','RECOVERED']


def test_waits_for_motion_and_does_not_restart_after_operator_stop(managed):
    controller,clock,events=managed
    controller.start()
    clock.now=40.
    controller.recover_offline(None,busy=True)
    clock.now=53.
    controller.recover_offline(None,busy=True)
    assert controller.recovery_status['state']=='WAIT_IDLE' and events==[('start',1)]
    controller.stop()
    clock.now=100.
    controller.recover_offline(None)
    assert controller.recovery_status['state']=='STOPPED'
    assert events==[('start',1),('stop',1)]


def test_retries_with_backoff_and_respects_application_shutdown(managed):
    controller,clock,events=managed
    controller.start()
    clock.now=40.
    controller.recover_offline(None)
    clock.now=53.
    controller.recover_offline(None)
    clock.now=80.
    controller.recover_offline(None)
    assert controller.recovery_status['state']=='RETRY_WAIT' and len(events)==3
    shutdown=threading.Event()
    shutdown.set()
    clock.now=95.
    controller.recover_offline(None,shutdown=shutdown)
    assert len(events)==3
    controller.recover_offline(None)
    assert len(events)==5


@pytest.mark.asyncio
async def test_reads_charger_by_default_even_when_soc_control_is_off(monkeypatch):
    vehicle,manager,pile=setup(monkeypatch,enabled=False)
    vehicle._battery=50.
    reads=[]
    def read(*args,**kwargs):
        reads.append(args[0]);return pile.read(*args,**kwargs)
    monkeypatch.setattr('seer_client.charger_app_manual.read_charger_app_status',read)
    await observe_waiting(manager)
    await observe_waiting(manager)
    assert reads==[manager.config.charger_ip]
    assert not pile.calls and not vehicle.io.calls


def test_start_result_reports_zero_current_then_actual_charge(monkeypatch):
    vehicle,manager,_=setup(monkeypatch)
    started=time.time()-6.
    note_start_exchange(manager,dict(action='start_charge',stage='REPLY_RECEIVED',request_at=started,
        acknowledged=True,ret_code=0),'AUTO_CHARGE',time.monotonic()-6.)
    note_do2(vehicle,{'DO':[{'id':2,'status':True}]},api=1013)
    note_amr(vehicle,{'charging':False},api=1007)
    manager._charge_charger_feedback=dict(observed_at=time.time(),monotonic=time.monotonic(),
        status={'output_current':0},output_active=False)
    check_start_feedback(manager)
    result=manager._charge_start_result
    assert result['state']=='NOT_CHARGING' and result['do2'] is True and result['amr_charging'] is False
    assert '충전기 출력 0 A' in result['message']
    assert result['request_source']=='AUTO_CHARGE'
    note_amr(vehicle,{'charging':True},api=1007)
    manager._charge_charger_feedback.update(status={'output_current':3},output_active=True)
    check_start_feedback(manager)
    assert manager._charge_start_result['state']=='CONFIRMED'
    assert manager._charge_start_result['output_current']==3


def test_ack_and_old_feedback_cannot_confirm_start(monkeypatch):
    vehicle,manager,_=setup(monkeypatch)
    note_do2(vehicle,{'DO':[{'id':2,'status':True}]},api=1013)
    note_amr(vehicle,{'charging':True},api=1007)
    manager._charge_charger_feedback=dict(observed_at=time.time(),monotonic=time.monotonic(),
        status={'output_current':3},output_active=True)
    note_start_exchange(manager,dict(action='start_charge',stage='REPLY_RECEIVED',request_at=time.time()+.01,
        acknowledged=True,ret_code=0),'AUTO_CHARGE',time.monotonic()-6.)
    check_start_feedback(manager)
    assert manager._charge_start_result['state']=='WAIT_FEEDBACK'
    assert manager._charge_start_result['do2'] is None and manager._charge_start_result['output_current'] is None
