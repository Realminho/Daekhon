"""Mirror the shared Auto Charge docking job without writing SQL commands."""
from .sql_bridge import _as_bool,_quoted


def sync(bridge,cursor,cfg,state,row,*,held_failed_dock=False):
    if bridge._active:return False # The existing SQL action observes its own result.
    move=_as_bool(row.get('amr_move'));complete=_as_bool(row.get('amr_move_complete'))
    target=str(row.get('amr_targetP') or '').strip()
    dock_request=(move and target.casefold()=='dock' and not held_failed_dock
        and not _as_bool(row.get('amr_docking')))
    def other_request(owner):
        residual=(owner or {}).get('residual_command')
        return (move and bool(target) and target.casefold()!='dock'
            and (residual is None or target.casefold()!=residual.casefold()))
    pending=getattr(bridge,'_auto_dock_complete',None)
    if pending:
        if not move:pending['residual_command']=None
        # Auto-only completion stays visible: pre-existing move=False/empty
        # cannot be mistaken for a *new* ACK of a command SQL never issued.
        if not complete or other_request(pending):
            if complete:bridge._write_handshake(cursor,cfg,complete=0);row['amr_move_complete']=False
            bridge._auto_dock_complete=None;bridge._completed_dock_waiting_ack=False
            bridge._record_event('AUTO_DOCK_COMPLETE_ACK','자동충전 도킹 완료 확인 해제 · 다음 현재 SQL 명령 검사')
        elif pending.get('sql_requested') or dock_request:
            pending['sql_requested']=True
            if dock_request:
                bridge._accept_dock_after_move(cfg)
            return False # Standard Dock complete ACK: move=False + target empty.
        else:return True
    info=dict(state.get('dock_coordination') or {})
    session=str(info.get('session') or '')
    watch=getattr(bridge,'_auto_dock_watch',None)
    generation=str(state.get('controller_instance_id') or '')
    replaced=bool(watch and generation and watch.get('controller_instance_id') and generation!=watch['controller_instance_id'])
    if watch and (replaced or session and session!=watch['session']):
        # A positively identified replacement is a new owner; missing feedback
        # by itself never marks the old job successful.
        bridge._record_event('AUTO_DOCK_SESSION_REPLACED',
            f"이전 자동도킹 {watch['session']} 미확인 종료 · 새 세션 {session} 추적",level='WARN')
        bridge._auto_dock_watch=None
        bridge._completed_dock_waiting_ack=False
        watch=None
        cursor.execute(f'UPDATE {_quoted(cfg.schema,cfg.table)} SET amr_moving=0, amr_move_complete=0 WHERE amr_id=?',(cfg.robot_id,))
        row.update(amr_moving=False,amr_move_complete=False);complete=False
    if watch and not session and not move and not target and not complete:
        # An explicit neutral reset can abandon a missing old session. It
        # cannot cancel a matching, still-running automatic job.
        bridge._auto_dock_watch=None
        bridge._record_event('AUTO_DOCK_MISSING_SESSION_RESET','모두 False 초기화 · 수신되지 않는 이전 자동도킹 감시 종료',level='WARN')
        return False
    if info.get('kind')=='CP_CHARGE':
        if watch and watch['session']==session:bridge._auto_dock_watch=None
        return False # Direct CP charging is not a completed camera docking job.
    if not watch:
        if (info.get('source')!='AUTO_CHARGE' or not session or (complete and bridge._completed_dock_waiting_ack)
                or session==getattr(bridge,'_auto_dock_seen','')
                or info.get('state') not in {'RUNNING','POST_DOCK_SOC','SUCCESS','WAIT_CHARGING'}):return False
        watch=dict(session=session,source='AUTO_CHARGE',mode=info.get('mode'),state='RUNNING',
            sql_requested=False,cancel_requested=False,controller_instance_id=generation)
        if complete and move and target and target.casefold()!='dock':
            watch['residual_command']=target
        bridge._auto_dock_watch=watch
        bridge._set_ignored_command('')
        bridge._record_event('AUTO_DOCK_OBSERVED','자동충전 도킹을 SQL 표에 반영 · 추가 도킹 전송 없음')
    if not move:watch['residual_command']=None
    if dock_request:watch['sql_requested']=True
    if session!=watch['session']:
        # Missing/freshness-filtered controller feedback never proves completion.
        return not other_request(watch)
    if dock_request:
        bridge._accept_dock_after_move(cfg)
    phase=info.get('state')
    if (phase=='RUNNING' and watch['sql_requested'] and not move and not watch['cancel_requested']):
        sender=bridge._dock_cancel_sender
        if sender:
            ok,message,_=sender(cfg.robot_key)
            watch['cancel_requested']=bool(ok)
            bridge._record_event('AUTO_DOCK_CANCEL' if ok else 'AUTO_DOCK_CANCEL_ERROR',str(message))
    if phase in {'RUNNING','POST_DOCK_SOC','WAIT_CHARGING'} and other_request(watch):
        bridge._record_event('AUTO_DOCK_NEXT_MOVE_WAIT','새 SQL 이동 요청 보존 · 도킹/충전 완료 및 SOC 후처리 종료 후 출발 준비')
        return True
    if phase=='SUCCESS' and not watch['cancel_requested']:
        from .dock_coordination import charging_complete
        if not charging_complete(info.get('result')):return not other_request(watch)
        if held_failed_dock:
            cursor.execute(f'UPDATE {_quoted(cfg.schema,cfg.table)} SET amr_moving=0, amr_move_complete=0 WHERE amr_id=?',(cfg.robot_id,))
            row.update(amr_moving=False,amr_move_complete=False)
            bridge._auto_dock_seen=session;bridge._auto_dock_watch=None;bridge._completed_dock_waiting_ack=False
            bridge._record_event('AUTO_DOCK_COMPLETE_AFTER_SQL_FAILURE',
                '별도 자동충전 도킹 완료 · 이전 SQL Dock 실패 유지')
            return True
        if other_request(watch):
            cursor.execute(f'UPDATE {_quoted(cfg.schema,cfg.table)} SET amr_moving=0, amr_move_complete=0 WHERE amr_id=?',(cfg.robot_id,))
            row.update(amr_moving=False,amr_move_complete=False)
            bridge._auto_dock_seen=session;bridge._auto_dock_watch=None;bridge._completed_dock_waiting_ack=False
            bridge._record_event('AUTO_DOCK_COMPLETE_NEXT_MOVE','자동도킹 완료 확인 · 새 SQL 위치 이동은 충전 종료/출발 준비 후 실행')
            return False
        cursor.execute(f'UPDATE {_quoted(cfg.schema,cfg.table)} SET amr_moving=0, amr_move_complete=1 WHERE amr_id=?',(cfg.robot_id,))
        row.update(amr_moving=False,amr_move_complete=True)
        bridge._auto_dock_seen=session;bridge._auto_dock_watch=None
        bridge._auto_dock_complete=dict(session=session,source='AUTO_CHARGE',state='COMPLETE',sql_requested=watch['sql_requested'],
            residual_command=watch.get('residual_command'))
        bridge._completed_dock_waiting_ack=True
        bridge._record_event('AUTO_DOCK_COMPLETE','자동충전 도킹/charging=true 완료 실확인 · moving=False · complete=True 유지')
        return True
    if phase in {'FAILED','CANCELLED'} or (phase=='SUCCESS' and watch['cancel_requested']):
        cursor.execute(f'UPDATE {_quoted(cfg.schema,cfg.table)} SET amr_moving=0, amr_move_complete=0 WHERE amr_id=?',(cfg.robot_id,))
        row.update(amr_moving=False,amr_move_complete=False)
        bridge._auto_dock_seen=session;bridge._auto_dock_watch=None
        message='자동충전 도킹 미완료/취소 · '+str(info.get('message') or phase)
        if watch['sql_requested'] and move and target.casefold()=='dock' and not held_failed_dock:
            bridge._record_failed_dock(cfg, 'AUTO_DOCK_FAILED', message)
        else:
            bridge._record_event('AUTO_DOCK_FAILED',message,level='ERROR')
        return not other_request(watch)
    if phase in {'RUNNING','POST_DOCK_SOC'}:
        cursor.execute(f'UPDATE {_quoted(cfg.schema,cfg.table)} SET amr_moving=1, amr_move_complete=0 WHERE amr_id=?',(cfg.robot_id,))
        row.update(amr_moving=True,amr_move_complete=False)
    # WAIT_CHARGING is not a proven successful camera dock.
    return not other_request(watch)
