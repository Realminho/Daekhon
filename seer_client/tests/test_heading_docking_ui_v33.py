"""Real settings routes, mode persistence, and SQL/Auto Charge mode-7 dispatch."""
from pathlib import Path
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest
from seer_client import heading_docking as seven
from seer_client.auto_charge import AutoChargeConfig
from seer_client.sql_bridge import SqlBridgeConfig
from seer_client.webui import _normalize_auto_charge_settings
from test_post_charge_dz_ui_v14 import ui
from test_post_charge_speed_ui_v13 import Handler


def test_heading_config_persists_in_sql_auto_and_environment(monkeypatch,tmp_path):
    from seer_client.launch_config import save_launch_config,load_launch_config
    monkeypatch.setenv('SEER_DOCK_CHARGE_DOCK_MODE',seven.MODE)
    assert AutoChargeConfig.from_env().dock_charge_mode==seven.MODE
    assert _normalize_auto_charge_settings({'dock_charge_mode':seven.MODE})['dock_charge_mode']==seven.MODE
    p=tmp_path/'launch.json'
    save_launch_config(p,sql={'camera_dock_mode':seven.MODE})
    assert SqlBridgeConfig.from_mapping(load_launch_config(p)['sql']).camera_dock_mode==seven.MODE


@pytest.mark.parametrize('csrf,password,heading,success',[
    (True,True,'-1.25',True),(False,True,'1',False),(True,False,'1',False),(True,True,'nan',False)])
def test_actual_save_route_requires_valid_binding_password_csrf_and_number(ui,csrf,password,heading,success):
    _,web=ui
    handler=Handler('/seer/docking/heading-start/save')
    web._dispatch_post(handler,dict(robot='seer:R1',csrf_token=web._csrf if csrf else 'bad',
        reauth_password='safe-fleet-secret-123' if password else 'bad',heading_deg=heading,
        speed_deg_s='1.5',tolerance_deg='.2'))
    assert handler.response[0]==302
    assert ('msg=' in handler.response[1])==success
    binding=web._seer_member_bindings['seer:R1']
    config=seven.load_settings(Path(binding['runtime_dir']),robot_ip=binding['vehicle_ip'])
    assert config['heading_deg']==(-1.25 if success else None)
    page=Handler('/camera?robot=seer%3AR1');web._dispatch_get(page)
    assert page.response[0]==200
    assert '7번 · 도킹 시작각' in page.response[1]
    assert '미리보기와 정답 저장은 3번' in page.response[1]
    assert 'value="marker_heading_align"' in page.response[1]


def test_mode7_live_choice_refresh_does_not_change_shared_preview_target(ui):
    from test_camera_selection_v27 import Selects
    from seer_client.webui import _render_seer_auto_charge_page
    from web import render
    _,web=ui
    handler=Handler('/seer/docking/mode-selection')
    web._dispatch_post(handler,dict(robot='seer:R1',csrf_token=web._csrf,
        live_dock_mode=seven.MODE,preview_target_mode='marker_charge_creep'))
    assert handler.response[0]==200 and handler.response[1]['ok']
    for _ in range(2):
        page=Handler('/camera?robot=seer%3AR1&refresh=1');web._dispatch_get(page)
        choices=Selects(page.response[1]).selected
        assert choices['dock-live-mode']==seven.MODE
        assert choices['dock-preview-target-mode']==choices['dock-save-target-mode']=='marker_charge_creep'
    assert 'value="marker_heading_align"' in _render_seer_auto_charge_page(web,render,{})


@pytest.mark.asyncio
@pytest.mark.parametrize('sql',[False,True])
async def test_live_and_sql_real_action_registry_use_configured_entry_and_mode7(monkeypatch,sql):
    from test_cp_auto_charge_policy import setup
    from test_sql_dock_landmark_v9 import adapter_for,action_for,sql_payload
    import seer_client.dock_charge as runtime
    c,manager,_=setup(monkeypatch,enabled=False,manual=True)
    manager.start=lambda:None
    manager.config=replace(manager.config,dock_charge_landmark='ENTRY')
    c.control=object()
    monkeypatch.setattr(seven,'load_plan',lambda *a:seven.checked(0.))
    run=AsyncMock(return_value='mode7 accepted')
    monkeypatch.setattr(runtime,'run_dock_charge',run)
    payload=sql_payload()
    next(p for p in payload['actionParameters'] if p['key']=='dock_mode')['value']=seven.MODE
    next(p for p in payload['actionParameters'] if p['key']=='approach_from_landmark')['value']=sql
    adapter=adapter_for(c)
    result=await adapter._action_registry.execute(action_for(payload),adapter)
    assert result.status.value=='FINISHED',result.description
    kw=run.await_args.kwargs
    assert kw['dock_mode']==seven.MODE and kw['landmark']=='ENTRY'
    assert kw['before_charge_enable'] is not None


@pytest.mark.asyncio
async def test_auto_charge_passes_mode7_to_shared_runtime(monkeypatch):
    from test_cp_auto_charge_policy import setup
    import seer_client.dock_charge as runtime
    c,manager,_=setup(monkeypatch,enabled=True,manual=False)
    c._x=c._y=0.;c._station=c._vda_node='ENTRY'
    manager.config=replace(manager.config,dock_charge_landmark='ENTRY',dock_charge_mode=seven.MODE)
    run=AsyncMock(return_value='mode7 accepted')
    monkeypatch.setattr(runtime,'run_dock_charge',run)
    await manager._auto_dock_charge_sequence()
    assert run.await_args.kwargs['dock_mode']==seven.MODE
    assert run.await_args.kwargs['landmark']=='ENTRY'
