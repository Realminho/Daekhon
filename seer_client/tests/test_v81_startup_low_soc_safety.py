"""v81 regression tests: no hardware/SQL/network or actual motion."""
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock
from dataclasses import replace

import pytest

from seer_client.sql_bridge import SqlBridge, SqlBridgeConfig
from seer_client.webui import _manual_charge_sql_block
from seer_client.operator_charge_stop import stop
from test_manual_charge_docked_v80 import parked_lm1
from test_stationary_emc_charge_v56 import at_cp


def bridge(tmp_path):
    return SqlBridge(config_path=tmp_path/'sql.json', state_provider=lambda k: {},
        command_sender=lambda *args: pytest.fail('Unexpected real motion'))


def test_sql_legacy_autoconnect_disabled_and_no_database_connection(tmp_path, monkeypatch):
    b = bridge(tmp_path)
    b._config = SqlBridgeConfig(server='test', auto_connect=True)
    monkeypatch.setattr(b, '_open_connection', lambda *args, **kw: pytest.fail('Unexpected connection'))
    b.start()
    try:
        assert not b.status()['enabled'] and not b.status()['connected']
        assert b.status()['await_neutral_command']
    finally:
        b.stop()


@pytest.mark.parametrize('target', ['LM6', 'Dock'])
def test_sql_stale_command_quarantined_until_neutral_then_new_request(tmp_path, target):
    b=bridge(tmp_path)
    b._enabled=True
    old=dict(amr_move=True,amr_targetP=target,amr_moving=False,amr_docking=True)
    before=old.copy()
    assert not b._startup_command_allowed(old)
    assert not b._startup_command_allowed(old)
    assert old==before and b.status()['await_neutral_command']
    assert not b._startup_command_allowed(dict(amr_move=False,amr_targetP=target,amr_moving=False))
    assert not b._startup_command_allowed(dict(amr_move=False,amr_targetP='',amr_moving=True))
    assert not b._startup_command_allowed(dict(amr_move=False,amr_targetP='',amr_moving=False,amr_docking=True))
    assert not b.status()['await_neutral_command']
    assert b._startup_command_allowed(old)
    b.disconnect()
    assert not b._startup_command_allowed(old)


def test_manual_charge_sql_quarantine_does_not_block_but_real_work_does():
    status=dict(enabled=True, await_neutral_command=True, active={},
        row=dict(amr_move=True,amr_targetP='LM6',amr_moving=False),config=dict(robot_key='seer:R1'))
    assert not _manual_charge_sql_block(status,'seer:R1')
    assert _manual_charge_sql_block(dict(status,active={'target':'LM6'}),'seer:R1')
    assert _manual_charge_sql_block(dict(status,row=dict(amr_moving=True)),'seer:R1')
    assert _manual_charge_sql_block(dict(status,await_neutral_command=False),'seer:R1')


@pytest.mark.asyncio
@pytest.mark.parametrize('do5',[True,False])
@pytest.mark.parametrize('soc',[80.,79.])
async def test_lm1_direct_charge_regardless_of_do5_or_controller_lm6(monkeypatch,do5,soc):
    v,m,p=parked_lm1(monkeypatch)
    m.config=replace(m.config,low_soc=80.,high_soc=85.)
    v._station='LM6'; v._battery=soc
    await v.io.set_do(5,do5); v.io.calls.clear()
    dock=AsyncMock(); monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',dock)
    await m.tick()
    assert (2,True) in v.io.calls and p.calls==['start_charge']
    assert not v.navigation.calls and not v.straight_mm_calls and not dock.await_count
    assert m._dock_charge_task is None


@pytest.mark.asyncio
async def test_manual_stop_above_low_then_equal_low_restarts_at_lm1(monkeypatch):
    v,m,p=parked_lm1(monkeypatch)
    m.config=replace(m.config,low_soc=80.,high_soc=85.)
    v._station='LM6'; v._battery=81.; p.current=10.
    await v.io.set_do(2,True)
    await stop(v)
    assert m._operator_charge_stop_verified and m._operator_charge_stop
    p.calls.clear();v.io.calls.clear()
    await m.tick()
    assert m._operator_charge_stop and not p.calls
    v._battery=80.
    await m.tick()
    assert not m._operator_charge_stop and p.calls==['start_charge']
    assert (2,True) in v.io.calls and not v.navigation.calls and not v.straight_mm_calls


@pytest.mark.asyncio
@pytest.mark.parametrize('reason',['unverified_stop','departure','camera_stop','motor_error','auto_off'])
async def test_low_soc_does_not_override_safety_or_maintenance(monkeypatch,reason):
    v,m,p=parked_lm1(monkeypatch)
    v._battery=50.;m._operator_charge_stop=True;m._operator_charge_stop_verified=True
    if reason=='unverified_stop':m._operator_charge_stop_verified=False
    elif reason=='departure':m._external_departure_override=True
    elif reason=='camera_stop':v._mode3_output_stop_requested=True
    elif reason=='motor_error':v._motor_fault_present=True
    else:m.config=replace(m.config,enabled=False)
    await m.tick()
    assert 'start_charge' not in p.calls and (2,True) not in v.io.calls
    assert not v.navigation.calls and not v.straight_mm_calls


@pytest.mark.asyncio
@pytest.mark.parametrize('do5',[True,False])
async def test_lm1_emc_with_live_confirmation_never_moves(monkeypatch,do5):
    v,m,p,dock=at_cp(monkeypatch,emc=True,manual=True)
    v._station='LM6'; await v.io.set_do(2,False); await v.io.set_do(5,do5);v.io.calls.clear()
    await m.tick()
    assert p.calls==['start_charge'] and (2,True) in v.io.calls
    assert v._physical_emergency and v._emergency and not v.navigation.calls and not dock.await_count


@pytest.mark.asyncio
@pytest.mark.parametrize('scenario',['blank','stale','moving','unknown_driving'])
async def test_ambiguous_vda_does_not_start_new_camera_approach(monkeypatch,scenario):
    v,m,p=parked_lm1(monkeypatch);v._battery=50.
    old=v._vda_position_provider
    def provider():
        s=old()
        if scenario=='blank':s.update(last_node_id='',x=9.,y=9.)
        elif scenario=='stale':s['updated_at_mono']=time.monotonic()-10.
        elif scenario=='moving':s['driving']=True
        else:s['driving']=None
        return s
    v._vda_position_provider=provider
    dock=AsyncMock();monkeypatch.setattr('seer_client.dock_charge.run_dock_charge',dock)
    await m.tick()
    assert not p.calls and not v.navigation.calls and not dock.await_count and m._dock_charge_task is None
