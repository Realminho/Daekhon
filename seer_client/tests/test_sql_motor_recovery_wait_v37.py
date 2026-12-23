"""SQL retains the exact move until real motor recovery completes; no hardware."""
import pytest
from test_sql_bridge_tb_amr import _bridge,FakeCursor
from seer_client.sql_bridge import SqlBridgeConfig


@pytest.mark.parametrize('cancel,change',[(False,False),(True,False),(False,True)])
def test_sql_waits_without_sending_and_then_sends_current_target_once(tmp_path,cancel,change):
    sent=[]
    b=_bridge(tmp_path,lambda key,target:(sent.append(target) or True,'ok','SQL-1'))
    cfg=SqlBridgeConfig(server='local',database='DB_AMR',robot_key='seer:1',robot_id='Lab2m')
    cur=FakeCursor();row=dict(amr_move=1,amr_move_complete=0,amr_targetP='LM2',amr_docking=0)
    state=dict(online=True,status='ERROR',driving=False,task_status=0,current_position='LM1',
        emergency='NONE',order_id='',motor_recovery_wait=True,motor_recovery_message='소프트 OFF 실확인 중')
    for _ in range(3):b._handle_command(cur,cfg,state,row)
    assert sent==[] and row['amr_targetP']=='LM2' and row['amr_move']==1 and not row['amr_move_complete']
    assert not any('amr_targetP=?' in q or 'amr_move=?' in q for q,_ in cur.calls)
    if cancel:row['amr_move']=0;row['amr_targetP']=''
    if change:row['amr_targetP']='LM3'
    state.update(motor_recovery_wait=False,status='IDLE')
    b._handle_command(cur,cfg,state,row);b._handle_command(cur,cfg,state,row)
    assert sent==([] if cancel else ['LM3' if change else 'LM2'])


def test_failed_recovery_keeps_sql_move_pending_without_false_complete(tmp_path):
    sent=[];b=_bridge(tmp_path,lambda *a:(sent.append(a) or True,'ok','SQL-1'))
    cfg=SqlBridgeConfig(server='local',database='DB_AMR',robot_id='Lab2m')
    row=dict(amr_move=1,amr_move_complete=0,amr_targetP='LM2',amr_docking=0)
    state=dict(online=True,driving=False,status='ERROR',task_status=0,motor_recovery_wait=True,
        motor_recovery_message='FAILED · 소프트 해제 미확인')
    for _ in range(4):b._handle_command(FakeCursor(),cfg,state,row)
    assert sent==[] and row['amr_move']==1 and row['amr_targetP']=='LM2' and not row['amr_move_complete']
