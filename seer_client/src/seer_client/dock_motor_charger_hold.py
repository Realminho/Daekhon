"""Keep charger START across all docking motor 0x2000, without resuming motion."""
import asyncio
import time


def arm_direct_cp(vehicle):
    """Record direct-CP power intent without fabricating a camera dock result."""
    recovery=getattr(vehicle,'motor_recovery',None)
    manager=getattr(vehicle,'auto_charge',None)
    if recovery is None or manager is None:return
    import uuid
    session=uuid.uuid4().hex
    manager._cp_motor_charge_session=session
    hold=dict(kind='CP_CHARGE',cp_session=session,action_id='auto-charge-direct-cp',
        token=(recovery.fault_serial,recovery.operator_stop_serial),dock_mode='direct_cp',
        session_started_at=time.time(),armed=True,retained=False,do2_on_requested=False,
        charger_start_requested=False,state='ARMED',updated_at=time.time())
    vehicle._dock_motor_charger_hold=hold
    _publish(vehicle,hold)


def arm_session(vehicle, action_id, token):
    status=getattr(vehicle,'_dock_charge_status',{}) or {}
    if status.get('dock_mode') not in {'classic','marker','marker_charge_creep','marker_pin_insert','marker_two_stage','marker_reapproach'}:
        return
    hold=dict(action_id=str(action_id), token=tuple(token), dock_mode=status.get('dock_mode'),
        session_started_at=status.get('started_at'), armed=True, retained=False,
        do2_on_requested=False, charger_start_requested=False, state='ARMED', updated_at=time.time())
    vehicle._dock_motor_charger_hold=hold
    if hold['dock_mode']=='marker_reapproach':vehicle._mode6_motor_charger_hold=hold
    _publish(vehicle,hold) # A new run must clear a previous run's retained STOP routing.


def arm(vehicle, action_id, token):
    # Compatibility entry for mode 6: its confirmed return permits power intent.
    if getattr(vehicle,'_mode6_return_verified_action','') != str(action_id):return
    if _current(vehicle) is None:arm_session(vehicle,action_id,token)
    note_do2_on(vehicle)
    note_start(vehicle)


def note_do2_on(vehicle):
    hold=_current(vehicle)
    if hold is not None:hold['do2_on_requested']=True


def note_start(vehicle):
    hold=_current(vehicle)
    if hold is not None:hold['charger_start_requested']=True


def cancel(vehicle, reason):
    hold=_current(vehicle)
    if hold is None:return
    hold.update(armed=False,state='CANCELLED',message=str(reason),updated_at=time.time())
    recovery=getattr(vehicle,'motor_recovery',None)
    outputs=getattr(recovery,'outputs',None)
    if outputs is not None and outputs.active and 2 in outputs.targets:
        outputs.targets[2]=False  # Explicit termination supersedes saved ON, including a late restore.
    _publish(vehicle,hold)


def _publish(vehicle, hold):
    status=getattr(vehicle,'_dock_charge_status',{})
    status['dock_motor_charger_hold_state']=hold['state']
    status['dock_motor_charger_hold_message']=hold.get('message','')
    recovery=getattr(vehicle,'motor_recovery',None)
    snapshot=getattr(vehicle,'_motor_recovery_status',None)
    if not isinstance(snapshot,dict):snapshot={};vehicle._motor_recovery_status=snapshot
    if recovery is not None:snapshot['dock_motor_charger_hold']=dict(hold)
    if hold.get('dock_mode')=='marker_reapproach':
        status['mode6_charger_hold_state']=hold['state']
        status['mode6_charger_hold_message']=hold.get('message','')
        if recovery is not None:snapshot['mode6_charger_hold']=dict(hold)


def _current(vehicle):
    hold=getattr(vehicle, '_dock_motor_charger_hold', None)
    if isinstance(hold,dict) and hold.get('kind')=='CP_CHARGE':
        manager=getattr(vehicle,'auto_charge',None)
        return hold if hold.get('armed') and hold.get('cp_session')==getattr(manager,'_cp_motor_charge_session',None) else None
    status=getattr(vehicle, '_dock_charge_status', {}) or {}
    if (not isinstance(hold, dict) or not hold.get('armed')
            or status.get('dock_mode') != hold.get('dock_mode')
            or status.get('action_id') != hold.get('action_id')
            or status.get('started_at') != hold.get('session_started_at')):
        return None
    return hold


def retain_on_motor_fault(vehicle):
    hold=_current(vehicle)
    if hold is None or hold.get('state') not in {'ARMED','RETAINED','RESTORING','VERIFIED','UNCONFIRMED'}:
        return False
    if not (hold.get('do2_on_requested') or hold.get('charger_start_requested')):return False
    if not allowed(vehicle,hold):return False
    from .motor_recovery_outputs import retain_failed_dock_do2
    if not retain_failed_dock_do2(vehicle, hold['token']):
        return False
    recovery=getattr(vehicle, 'motor_recovery', None)
    if recovery is not None and recovery._closing:
        return False
    serial=getattr(recovery,'fault_serial',None)
    if hold.get('restoration_completed') and hold.get('finished_fault_serial')==serial:
        return False  # This incident finished its five-second charge confirmation.
    if hold.get('restoration_completed'):
        hold.update(restoration_completed=False,post_restore_good_since=None,
            post_restore_last_sample=None,post_restore_last_verified=None)
    changed=hold.get('fault_serial',serial) != serial
    if changed:
        from .motor_recovery import fault_motors,DEFAULT_MOTORS
        if not fault_motors(getattr(vehicle,'_controller_alarms',{}),recovery._names() if recovery else DEFAULT_MOTORS):return False
    hold['fault_serial']=serial
    hold['charging_seen']=(bool(hold.get('charging_seen')) or bool(getattr(vehicle,'_charging',False))
        or (getattr(vehicle,'_dock_charge_status',{}) or {}).get('state')=='success')
    if hold['charging_seen'] and hold.get('do2_on_requested'):
        hold['charger_start_requested']=True
        hold['charger_intent_source']='CHARGING_BEFORE_MOTOR_FAULT'
    state=hold['state'] if not changed and hold['state'] in {'VERIFIED','UNCONFIRMED','RESTORING'} else 'RETAINED'
    hold.update(retained=True, state=state, updated_at=time.time())
    status=getattr(vehicle, '_dock_charge_status', {})
    status['dock_motor_charger_retained_motor_0x2000']=True
    status['dock_motor_charger_hold_message']='모터 0x2000 · 충전기 STOP 생략 · 모터 복구 후 DO2/START 실상태 재확인'
    if hold.get('dock_mode')=='marker_reapproach':status['mode6_charger_retained_motor_0x2000']=True
    _publish(vehicle,hold)
    return True


def allowed(vehicle,hold):
    from .high_soc_watch import restart_blocked
    if restart_blocked(vehicle):return False
    recovery=getattr(vehicle,'motor_recovery',None)
    manager=getattr(vehicle,'auto_charge',None)
    if (recovery is not None and (recovery.abort_requested or recovery._closing
            or recovery.operator_stop_serial!=hold['token'][1])):return False
    if (getattr(manager,'_charger_cp_departure_requested',False)
            or getattr(manager,'_external_departure_override',False)):return False
    from .dock_charge_policy import high_due
    if high_due(vehicle):return False
    status=getattr(vehicle,'_dock_charge_status',{}) or {}
    if hold.get('state')=='VERIFIED' or status.get('state')=='success':
        from .charge_motion import robot_stopped
        if not robot_stopped(vehicle):return False
    from .motor_recovery import fault_motors,MotorRecoveryError,DEFAULT_MOTORS
    try:fault_motors(getattr(vehicle,'_controller_alarms',{}),recovery._names() if recovery is not None else DEFAULT_MOTORS)
    except MotorRecoveryError:return False
    return True


def termination_reason(vehicle,hold):
    """Only explicit normal endings permanently discard the saved ON intent.

Owned recovery EMC, old velocity feedback, missing feedback, and read errors
are pauses, not evidence that an operator asked to end charging.
"""
    from .high_soc_watch import restart_blocked
    if restart_blocked(vehicle):return 'HIGH_SOC'
    recovery=getattr(vehicle,'motor_recovery',None)
    manager=getattr(vehicle,'auto_charge',None)
    if recovery is not None and recovery.operator_stop_serial!=hold['token'][1]:return 'USER_STOP'
    if recovery is not None and recovery._closing:return 'SHUTDOWN'
    if getattr(manager,'_charger_cp_departure_requested',False) or getattr(manager,'_external_departure_override',False):return 'EXTERNAL_DEPARTURE'
    from .dock_charge_policy import high_due
    if high_due(vehicle):return 'HIGH_SOC'
    return ''


def pending(vehicle):
    hold=_current(vehicle)
    if not hold:return False
    return retain_on_motor_fault(vehicle)


def _guard(vehicle, hold):
    from .motor_recovery_outputs import retain_failed_dock_do2
    if _current(vehicle) is not hold or not allowed(vehicle,hold) or not retain_failed_dock_do2(vehicle, hold['token']):
        raise RuntimeError('DOCK_MOTOR_CHARGER_HOLD_CANCELLED: 사용자 정지/취소/안전/다른 오류로 START 유지 종료')
    recovery=getattr(vehicle, 'motor_recovery', None)
    manager=getattr(vehicle, 'auto_charge', None)
    if (recovery is None or recovery.abort_requested or recovery._closing
            or recovery.fault_serial != hold.get('fault_serial')
            or getattr(manager, '_charger_cp_departure_requested', False)):
        raise RuntimeError('DOCK_MOTOR_CHARGER_HOLD_CANCELLED: 정지/종료/CP 출발 요청')
    from .dock_charge_policy import guard_motor_start
    guard_motor_start(vehicle)


def restore_do2_intent(vehicle, outputs):
    hold=_current(vehicle)
    if not hold or not hold.get('retained') or hold.get('state')!='RETAINED' or not hold.get('do2_on_requested'):
        return
    try:
        _guard(vehicle,hold)
    except RuntimeError as exc:
        if str(exc).startswith('MOTOR_CHARGE_POLICY_WAIT_SOC'):
            hold.update(message='최신 SOC 수신 후 DO2/충전 복원 판단 대기')
            _publish(vehicle,hold)
            return
        cancel(vehicle,str(exc))
        return
    # Only a recorded power-on request from this same session may supersede an older OFF sample.
    # Physical restoration still goes through the existing API1013/6001 check.
    outputs.targets[2]=True
    outputs.publish('HOLDING',source='DOCK_SESSION_DO2_ON_INTENT')


def note_do2_reassertion(vehicle):
    """A confirmed OFF -> requested ON needs a new charger START this cycle."""
    hold=_current(vehicle)
    if not hold or hold.get('restoration_completed') or not hold.get('retained') or not (hold.get('charger_start_requested') or hold.get('charging_seen')):return
    if not hold.get('do2_restart_required'):
        hold.update(do2_restart_required=True,fresh_start_sent=False,
            restart_reason='DO2_OFF_DURING_MOTOR_RECOVERY',restart_started_at=time.time())
    hold.update(state='RETAINED',do2_on_requested=True)
    _publish(vehicle,hold)


async def restore_after_motor_recovery(vehicle):
    from .dock_charge_policy import refresh_soc
    decision=await refresh_soc(vehicle)
    if decision=='STOP_HIGH':
        from .high_soc_watch import tick
        await tick(vehicle.auto_charge)
        return None
    if decision in {'STOP_END','WAIT_SOC'}:return False
    from .motor_charger_restore import restore
    result=await restore(vehicle)
    from .dock_charge_policy import motor_decision,mark_high_stop
    if motor_decision(vehicle)=='STOP_HIGH':
        mark_high_stop(vehicle)
        from .high_soc_watch import tick
        await tick(vehicle.auto_charge)
        return None
    return result
