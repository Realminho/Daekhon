import pytest
from test_post_charge_dz_ui_v14 import ui
from test_post_charge_speed_ui_v13 import Handler
from seer_client.sql_bridge import SqlBridge,SqlBridgeConfig
from test_sql_bridge_tb_amr import FakeCursor


def case(tmp_path,sender):
    b=SqlBridge(config_path=tmp_path/'sql.json',state_provider=lambda key:{},
        command_sender=lambda *a:(False,'not used',''),dock_sender=sender)
    cfg=SqlBridgeConfig(server='local',database='DB_AMR',robot_key='seer:1',robot_id='Lab2m')
    state=dict(online=True,driving=False,status='IDLE',task_status=0,current_position='LM6',
        emergency='NONE',order_id='',camera_dock_live_active=False)
    row=dict(amr_docking=False,amr_move=False,amr_moving=False,amr_move_complete=False,
        amr_currentP='LM6',amr_targetP='',amr_charge=46)
    return b,cfg,state,row,FakeCursor()


def test_false_reset_then_new_dock_never_creates_true_docking_reason(tmp_path):
    calls=[]
    b,cfg,s,row,cur=case(tmp_path,lambda key:(calls.append('dock') or True,'ok','dock-1'))
    b._handle_command(cur,cfg,s,row)
    row.update(amr_move=True,amr_targetP='Dock')
    b._handle_command(cur,cfg,s,row);b._handle_command(cur,cfg,s,row)
    assert calls==['dock'] and b.status()['active']['phase']=='docking'
    assert b.status()['last_received_row']['amr_docking'] is False


def test_transient_send_failure_retries_current_false_row_without_reset_or_false_true_label(tmp_path,monkeypatch):
    import seer_client.sql_bridge as module
    now=[1000.];monkeypatch.setattr(module.time,'time',lambda:now[0]);calls=[]
    def send(key):
        calls.append('dock')
        return (False,'camera transport unavailable','') if len(calls)==1 else (True,'ok','dock-2')
    b,cfg,s,row,cur=case(tmp_path,send)
    b._handle_command(cur,cfg,s,row)
    row.update(amr_move=True,amr_targetP='Dock')
    b._handle_command(cur,cfg,s,row)
    info=b.status()['command_failure']
    assert info['reason']=='DOCK_SEND_ERROR' and info['received_row']['amr_docking'] is False
    assert 'camera transport unavailable' in info['message']
    b._handle_command(cur,cfg,s,row);assert calls==['dock']
    now[0]+=6.
    b._handle_command(cur,cfg,s,row);b._handle_command(cur,cfg,s,row)
    assert calls==['dock','dock'] and b.status()['active']['phase']=='docking'
    assert not any(e['event']=='MOVE_IGNORED_LATCH' for e in b.recent_events())


def test_true_row_becomes_false_current_row_is_rechecked_without_move_reset(tmp_path):
    calls=[];b,cfg,s,row,cur=case(tmp_path,lambda key:(calls.append(1) or True,'ok','dock-1'))
    row.update(amr_docking=True,amr_move=True,amr_targetP='Dock')
    b._handle_command(cur,cfg,s,row);assert calls==[]
    assert b.status()['command_failure']['received_row']['amr_docking'] is True
    row['amr_docking']=False
    b._handle_command(cur,cfg,s,row);assert calls==[1]


def test_dock_waits_for_motor_recovery_and_does_not_duplicate_existing_camera(tmp_path):
    calls=[];b,cfg,s,row,cur=case(tmp_path,lambda key:(calls.append(1) or True,'ok','dock-1'))
    row.update(amr_move=True,amr_targetP='Dock');s['motor_recovery_wait']=True
    b._handle_command(cur,cfg,s,row);assert calls==[]
    s.update(motor_recovery_wait=False,camera_dock_live_active=True)
    b._handle_command(cur,cfg,s,row);assert calls==[]
    s['camera_dock_live_active']=False
    b._handle_command(cur,cfg,s,row);assert calls==[1]


@pytest.mark.parametrize('false_value',[False,0,'false','0'])
def test_real_sql_page_shows_actual_send_error_for_false_row(ui,monkeypatch,false_value):
    from types import SimpleNamespace
    import re,time
    app,web=ui
    row=dict(amr_id='Lab2m',amr_docking=false_value,amr_move=True,amr_moving=False,
        amr_move_complete=False,amr_currentP='LM6',amr_targetP='Dock',amr_charge=46)
    failure=dict(reason='DOCK_SEND_ERROR',message='camera transport unavailable',retry_at=time.time()+5.,received_row=row)
    state=dict(config=dict(robot_key='seer:R1'),connected=True,enabled=True,row=row,
        ignored_command_target='Dock',command_failure=failure,last_received_row=row)
    monkeypatch.setattr(web,'_seer_sql_bridge',SimpleNamespace(status=lambda:state,
        dependency_status=lambda:(True,'offline fake'),fetch_rows=lambda **kw:[row]))
    h=Handler('/sql');web._dispatch_get(h)
    assert h.response[0]==200
    html=h.response[1]
    banner=re.search(r'id="sql-interlock-banner"[^>]*>(.*?)<span',html,re.S).group(1)
    assert 'docking=False' in banner and 'DOCK_SEND_ERROR' in banner
    assert 'camera transport unavailable' in banner and 'docking=True' not in banner
    assert 'sql-command-debug' in html and 'last_received_row' in html
    assert '그 명령을 대기시켰다가 docking=False가 되었을 때 자동 실행하지 않으며' not in html


def test_sql_page_reports_accepted_dock_failure_waiting_for_reset(ui, monkeypatch):
    from types import SimpleNamespace
    import re

    _, web = ui
    row = dict(amr_id='Lab2m', amr_docking=False, amr_move=True, amr_moving=False,
               amr_move_complete=False, amr_currentP='LM1', amr_targetP='DOCK', amr_charge=46)
    failure = dict(reason='DOCK_FAILED', message='NEAR_TARGET_NO_ROOM_FOR_CONFLICT')
    status = dict(config=dict(robot_key='seer:R1'), connected=True, enabled=True, row=row,
                  failed_dock_command=failure)
    monkeypatch.setattr(web, '_seer_sql_bridge', SimpleNamespace(
        status=lambda: status, dependency_status=lambda: (True, 'offline fake'),
        fetch_rows=lambda **kwargs: [row]))
    handler = Handler('/sql')
    web._dispatch_get(handler)
    assert handler.response[0] == 200
    banner = re.search(r'id="sql-interlock-banner"[^>]*>(.*?)<span', handler.response[1], re.S).group(1)
    assert '재실행 차단' in banner and 'NEAR_TARGET_NO_ROOM_FOR_CONFLICT' in banner
    assert 'move=False + targetP=빈값' in banner
