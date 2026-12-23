"""Explicit START after a motor-related DO2 cycle, with real charge proof."""
import asyncio
import time
from .dock_motor_charger_hold import _current,_guard,_publish,termination_reason
from .charge_watch_log import trace

RESTORE_WINDOW_S=3.
RETRY_INTERVAL_S=3.


@trace('MOTOR_CHARGE_RESTORE')
async def restore(vehicle):
    hold=_current(vehicle)
    if not hold or not hold.get('retained'):return None
    if hold.get('restoration_completed'):return None
    if not (hold.get('charger_start_requested') or hold.get('charging_seen')):
        hold.update(state='VERIFIED',message='충전 START/충전 이력 없음 · 새 충전 세션은 만들지 않음')
        _publish(vehicle,hold)
        return None
    if time.monotonic() < hold.get('charger_read_retry_at', 0.):
        return False
    hold['charger_start_requested']=True
    from .mode3_charger import _charger_ip,_wire_call
    from .mode3_charger_keeper import _readback
    from .charger_app_manual import read_charger_app_status,send_charger_control
    from .motor_recovery_outputs import read_outputs
    from .webui import ChargerSequenceBlocked, _SEER_CHARGER_TX_LOCK, _charger_status_fields
    from .verified_charge_keep import ChargerStatusUnverified, STATUS_RETRY_MIN_S, STATUS_RETRY_MAX_S
    recovery=vehicle.motor_recovery
    hold.update(state='RESTORING',message='DO2 ON 실확인 후 충전기 MANUAL/새 START/실제 충전 확인')
    recovery._publish('VERIFYING',hold['message'])
    lock=False;start_issued=False
    until=asyncio.get_running_loop().time()+RESTORE_WINDOW_S
    last={}

    def emit(stage,message):
        hold.update(charger_restore_stage=stage,message=message,updated_at=time.time())
        recovery.client._motor_recovery_status['charger_start_recovery']=dict(
            stage=stage,message=message,restart_required=bool(hold.get('do2_restart_required')),
            start_requests=int(hold.get('restart_start_requests',0)),
            last_request=hold.get('last_request'),readback=hold.get('readback_19106'),updated_at=time.time())
        _publish(vehicle,hold)

    def budget():
        left=until-asyncio.get_running_loop().time()
        if left<=0:raise RuntimeError('CHARGER_CHARGE_UNCONFIRMED: START 후 실제 충전 실확인 대기 · '+str(last))
        return dict(connect_timeout_s=min(.2,left/4),response_timeout_s=min(.4,left/2),total_timeout_s=left)

    async def guard():
        from .dock_charge_policy import refresh_soc,guard_motor_start
        await refresh_soc(vehicle)
        guard_motor_start(vehicle)
        _guard(vehicle,hold)
        await recovery._safe_and_stopped(samples=1)
        data=await asyncio.wait_for(vehicle.io.query(),timeout=1.5)
        if (hold.get('do2_on_requested') or hold.get('do2_restart_required')) and read_outputs(data).get(2) is not True:
            raise RuntimeError('DOCK_MOTOR_CHARGER_DO2_UNCONFIRMED: DO2 실제 ON 미확인 · START 보류')
        _guard(vehicle,hold)

    async def command(action):
        nonlocal start_issued
        await guard()
        def wire_guard():
            from .dock_charge_policy import guard_motor_start
            guard_motor_start(vehicle)
            _guard(vehicle,hold)
        if action=='start_charge':
            start_issued=True
            hold['restart_start_requests']=int(hold.get('restart_start_requests',0))+1
            hold['last_start_mono']=time.monotonic()
            hold['start_charge_baseline_seq']=int(getattr(vehicle,'_charging_status_seq',0) or 0)
            emit('START_REQUEST','요청된 DO2 상태 확인 · 충전기 START 새 요청')
        else:emit('MANUAL_REQUEST','충전기 수동 모드 요청 후 START 준비')
        reply=None;error=''
        try:
            reply=await _wire_call(send_charger_control,_charger_ip(vehicle),action,
                protocol='rbk16',message_type=1001,manual_mode_for_stop=True,
                before_send=wire_guard,**budget())
        except (OSError,TimeoutError,ValueError) as exc:
            error=str(exc) or type(exc).__name__
        hold['last_request']=dict(action=action,response=reply,error=error,at=time.time())
        if action=='start_charge':
            hold['fresh_start_sent']=True
            hold['start_acknowledged']=bool(isinstance(reply,dict) and reply.get('acknowledged'))
        await guard()

    try:
        await guard()
        while not _SEER_CHARGER_TX_LOCK.acquire(blocking=False):
            _guard(vehicle,hold);budget();await asyncio.sleep(.02)
        lock=True
        # Give the charger handshake its own budget after IO/safety/lock checks.
        until=asyncio.get_running_loop().time()+RESTORE_WINDOW_S
        while True:
            await guard()
            timeouts = budget()
            try:
                payload = await _wire_call(read_charger_app_status, _charger_ip(vehicle), **timeouts)
                physical, initial = _charger_status_fields(payload)
            except (OSError, EOFError, ValueError, ChargerSequenceBlocked) as exc:
                raise ChargerStatusUnverified(str(exc) or type(exc).__name__) from exc
            await guard()
            hold.update(charger_read_retry_at=0., charger_read_retry_delay=0.)
            last=_readback(physical,initial);hold['readback_19106']=last
            current=last['output_current']
            measured_charge=current is not None and current>.3
            fresh_amr=(int(getattr(vehicle,'_charging_last_true_seq',0) or 0)>
                       int(hold.get('start_charge_baseline_seq',0) or 0)
                       and getattr(vehicle,'_charging',False) is True)
            # A mode label or old START bit never outweighs measured zero current.
            real_charge=measured_charge or (current is None and fresh_amr and last['physical_charging'])
            force_start=hold.get('do2_restart_required') and not hold.get('fresh_start_sent')
            if last['is_manual'] is True and real_charge and not force_start:
                hold.update(state='VERIFIED',do2_restart_required=False,charging_seen=True,
                    post_restore_last_verified=time.monotonic(),
                    charger_verification_source='OUTPUT_CURRENT' if measured_charge else 'FRESH_AMR_CHARGING',
                    message='DO2 ON · 충전기 START/실제 충전 확인 완료',updated_at=time.time())
                emit('CHARGING_VERIFIED',hold['message'])
                return True
            if last['is_manual'] is False:
                await command('manual_mode')
            elif last['is_manual'] is True:
                if time.monotonic()-float(hold.get('last_start_mono',-float('inf')))>=RETRY_INTERVAL_S:
                    await command('start_charge')
                else:emit('WAIT_CHARGING','START 요청 후 실제 전류/새 charging 응답 대기')
            else:raise ValueError('DOCK_MOTOR_CHARGER_MANUAL_UNCONFIRMED: 수동 모드 실상태 미수신')
            await asyncio.sleep(min(.05,max(0.,until-asyncio.get_running_loop().time())))
            budget()
    except (Exception,asyncio.CancelledError) as exc:
        from .charge_motion import robot_stopped
        ending=termination_reason(vehicle,hold)
        cancelled=isinstance(exc,asyncio.CancelledError) or bool(ending) or _current(vehicle) is not hold
        from .postdock_motion import ignore_passive_feedback
        unsafe=((not robot_stopped(vehicle) and not ignore_passive_feedback(vehicle)) or getattr(vehicle,'_blocked',False)
            or getattr(vehicle,'_physical_emergency',False) is True or getattr(vehicle,'_soft_emergency',False) is True)
        hold.update(state='CANCELLED' if cancelled else 'UNCONFIRMED',message=str(exc) or type(exc).__name__,updated_at=time.time())
        stage = 'CANCELLED' if cancelled else 'WAIT_RETRY'
        if not cancelled and isinstance(exc, ChargerStatusUnverified):
            delay = min(STATUS_RETRY_MAX_S, max(STATUS_RETRY_MIN_S, 2 * hold.get('charger_read_retry_delay', 0.)))
            hold.update(charger_read_retry_at=time.monotonic()+delay, charger_read_retry_delay=delay)
            hold['message'] = f'모터 복구 후 충전기 통신 재연결 · {exc} · {delay:g}초 후 재조회'
            stage = 'WAIT_CHARGER_STATUS'
        emit(stage,hold['message'])
        # A fresh exact motor incident retains charge intent. A real operator
        # interruption still drains a late START and sends its serialized STOP.
        motor_fault=getattr(vehicle,'_motor_fault_present',False)
        if start_issued and lock and (cancelled or unsafe and not motor_fault):
            try:
                manager=getattr(vehicle,'auto_charge',None)
                if callable(getattr(manager,'record_charge_off',None)):
                    manager.record_charge_off('MOTOR_CHARGER_RESTORE_ABORT','충전 START 복원 중단: '+str(exc))
                await _wire_call(send_charger_control,_charger_ip(vehicle),'stop_charge',
                    protocol='rbk16',message_type=1001,manual_mode_for_stop=True,
                    connect_timeout_s=.2,response_timeout_s=.4,total_timeout_s=1.)
            except Exception as cleanup:hold['stop_error']=str(cleanup)
        if isinstance(exc,asyncio.CancelledError):raise
        return False
    finally:
        if lock:_SEER_CHARGER_TX_LOCK.release()
        _publish(vehicle,hold)
