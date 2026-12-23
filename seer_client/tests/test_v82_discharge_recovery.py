"""Simulation tests only: never connect to a physical robot or charger."""
import asyncio
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from seer_client import adapter_recovery, discharge_supervision, low_soc_cp_retry, verified_charge_keep, watchdog_bridge
from seer_client.client import SeerClient
from seer_client.protocol import ApiPort
from seer_client.charge_watch_log import note_amr, note_do2
from test_low_soc_cp_idle_retry_v79 import pending_charge, age_wait
from test_charge_no_output_v77 import docked_charge
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import run_watchdog as watchdog


@pytest.mark.asyncio
async def test_state_link_reconnect_does_not_stop_docking_or_charge():
    client=SimpleNamespace(_running=True,_ports={ApiPort.STATE:object()},
        status_service=SimpleNamespace(poll_once=AsyncMock()),is_connected=lambda:True,
        _poll_task=SimpleNamespace(done=lambda:False),_teardown_ports=AsyncMock(),
        connect_socket=AsyncMock(),connect=AsyncMock())
    await SeerClient.reconnect(client)
    client.status_service.poll_once.assert_awaited_once()
    client._teardown_ports.assert_not_awaited()
    client.connect_socket.assert_not_awaited()


@pytest.mark.parametrize('case',['fresh','stale_vda','stale_direct','motion','busy','missing_speed','active_action','pending_order'])
def test_safe_idle_requires_positive_fresh_evidence(case):
    now=time.time()
    snap=SimpleNamespace(state_ts=now,driving=False,action_states=[],node_states=[])
    state=dict(updated_at=now,task_status=0,recovery_safety=dict(stopped=True,task_idle=True,busy=False))
    if case=='stale_vda':snap.state_ts-=20
    elif case=='stale_direct':state['updated_at']-=20
    elif case=='motion':snap.driving=True
    elif case=='busy':state['recovery_safety']['busy']=True
    elif case=='missing_speed':state['recovery_safety']['stopped']=None
    elif case=='active_action':snap.action_states=[{'actionStatus':'RUNNING'}]
    elif case=='pending_order':snap.node_states=[{'nodeId':'LM6'}]
    assert adapter_recovery.safe_idle(snap,state)==(case=='fresh')


@pytest.mark.asyncio
async def test_same_scope_low_soc_rearm_after_cooldown_requires_fresh_no_output(monkeypatch):
    vehicle, manager, charger=await pending_charge(monkeypatch)
    await manager.tick();age_wait(manager,16.);await manager.tick();await manager.tick()
    assert manager._low_soc_cp_rearm_count==1
    assert manager._auto_cycle_active
    before=len(charger.calls)
    assert not await low_soc_cp_retry.tick(manager,at_cp=True)
    manager._low_soc_cp_rearm_at=0.
    manager._charge_keep_charger_read_at=0.
    manager._charge_keep_retry_at=0.
    manager._charge_charger_feedback={}
    assert not await low_soc_cp_retry.tick(manager,at_cp=True)
    # Two fresh sources: actual non-charging AMR and a new zero-output reply.
    now=time.monotonic()
    manager._charge_charger_feedback=dict(monotonic=now,observed_at=time.time(),request_at=time.time(),status={'output_current':0.},output_active=False)
    manager._charge_charger_last_read=dict(monotonic=now,ok=True)
    await low_soc_cp_retry.tick(manager,at_cp=True)
    age_wait(manager,16.)
    assert await low_soc_cp_retry.tick(manager,at_cp=True)
    assert manager._low_soc_cp_rearm_count==2 and not manager._auto_cycle_active
    assert len(charger.calls)==before and not vehicle.navigation.calls
    assert manager._low_soc_cp_rearm_at-time.monotonic()>=239.


@pytest.mark.asyncio
async def test_long_charger_outage_uses_bounded_read_probe_and_restarts_after_fresh_reply(monkeypatch):
    _,manager,charger=await docked_charge(monkeypatch)
    manager._charge_keep_charger_failed_since=time.monotonic()-90.
    manager._charge_keep_charger_failures=5
    manager._charge_keep_retry_at=time.monotonic()+50.
    calls=[]
    original=charger.read
    def read(*args,**kw):
        calls.append(kw);return original(*args,**kw)
    monkeypatch.setattr('seer_client.charger_app_manual.read_charger_app_status',read)
    await verified_charge_keep.tick(manager)
    assert calls[0]['total_timeout_s']==3.
    assert charger.calls==['start_charge']
    assert manager._charge_keep_charger_failed_since is None


def test_risk_alert_escalation_and_repeat_without_new_commands(monkeypatch):
    events=[]
    monkeypatch.setattr(discharge_supervision,'record',lambda v,k,d:events.append((k,d)))
    c=SimpleNamespace(is_connected=lambda:True)
    m=SimpleNamespace(client=c,config=SimpleNamespace(enabled=True),auto_cycle_active=True)
    soc=dict(value=9.,fresh=True,band='LOW')
    discharge_supervision.supervise(m,soc,0.)
    assert m._discharge_alerts['BATTERY_CRITICAL']['severity']=='CRITICAL'
    discharge_supervision.supervise(m,soc,60.)
    assert m._discharge_alerts['CHARGE_UNCONFIRMED']['severity']=='WARNING'
    discharge_supervision.supervise(m,soc,181.)
    assert m._discharge_alerts['CHARGE_UNCONFIRMED']['severity']=='CRITICAL'
    assert sum(k=='DISCHARGE_ALERT' and d['code']=='BATTERY_CRITICAL' for k,d in events)==2
    c.is_connected=lambda:False
    discharge_supervision.supervise(m,dict(value=9.,fresh=False,band='UNKNOWN'),182.)
    discharge_supervision.supervise(m,dict(value=9.,fresh=False,band='UNKNOWN'),243.)
    assert m._discharge_alerts['AMR_STATE_UNAVAILABLE']['soc_fresh'] is False


@pytest.mark.parametrize('phase,pid,requested,safe,allowed',[
    ('running',42,True,True,False),('starting',None,True,True,False),
    ('stopped',None,True,True,True),('exited',None,True,False,False),
    ('stopped',None,False,False,True)])
def test_watchdog_never_duplicates_or_restarts_unknown(phase,pid,requested,safe,allowed):
    row=dict(phase=phase,pid=pid,requested=requested,safe=safe,safe_at=100.)
    assert watchdog.restart_allowed([row],now=101.,alive=lambda p:p==42)[0]==allowed
    if requested:
        assert not watchdog.restart_allowed([row],now=120.,alive=lambda p:p==42)[0]


def test_watchdog_registry_preserves_operator_stop(tmp_path,monkeypatch):
    monkeypatch.setenv('SEER_WATCHDOG_ROOT',str(tmp_path))
    monkeypatch.setenv('SEER_WATCHDOG_RESUME','1')
    controller=SimpleNamespace(_log_path=tmp_path/'AMR'/'seer.log',_process=None,_run_requested=False,
        _started_wall_at=None,controller_status_path=tmp_path/'status.json')
    assert watchdog_bridge.publish_process(controller,'stopped')
    assert not watchdog_bridge.startup_requested(controller,True)
    controller._run_requested=True
    assert watchdog_bridge.publish_process(controller,'exited')
    assert watchdog_bridge.startup_requested(controller,False)


def test_watchdog_real_child_restart_when_safe_then_operator_stop(tmp_path,monkeypatch):
    monkeypatch.setattr(watchdog,'ROOT',tmp_path)
    monkeypatch.setattr(watchdog,'POLL_S',.02)
    monkeypatch.setattr(watchdog,'RESTART_BACKOFF_S',(.01,))
    monkeypatch.delenv('SEER_WATCHDOG_ALERT_URL',raising=False)
    child=tmp_path/'run_webui.py'
    child.write_text('''import os,time,json,pathlib\nb=pathlib.Path(os.environ['SEER_WATCHDOG_ROOT'])\nr=os.environ['SEER_WATCHDOG_RESUME']\nwith (b/'runs.txt').open('a') as f:f.write(r+'\\n')\n(b/'adapter-demo.json').write_text(json.dumps(dict(phase='stopped',requested=True,safe=True,safe_at=time.time())))\nif r=='1':(b/'operator-stop.json').write_text('{}')\n''')
    base=tmp_path/'watch'
    assert watchdog.run([],base)==0
    assert (base/'runs.txt').read_text().splitlines()==['0','1']


def test_external_watchdog_detects_fresh_vda_without_webui(tmp_path,monkeypatch):
    monkeypatch.delenv('SEER_WATCHDOG_ALERT_URL',raising=False)
    now=time.time();base=tmp_path;vda=base/'state.json';status=base/'controller.json'
    vda.write_text(json.dumps(dict(updated_at=now,errors=[])))
    status.write_text(json.dumps(dict(updated_at=now,auto_charge_soc_status=dict(fresh=True,value=9.,age_s=0.))))
    watchdog_bridge.write(base/'adapter-demo.json',dict(phase='running',requested=True,pid=os.getpid(),name='DEMO',started_at=now-30,status_path=str(status),vda_path=str(vda)))
    a=watchdog.Alerts(base);off={}
    watchdog.monitor_adapters(base,a,off,now)
    assert not off and 'BATTERY_LOW:DEMO' in a.last
    watchdog.monitor_adapters(base,a,off,now+20)
    watchdog.monitor_adapters(base,a,off,now+81)
    assert 'ADAPTER_OFFLINE:DEMO' in a.last
