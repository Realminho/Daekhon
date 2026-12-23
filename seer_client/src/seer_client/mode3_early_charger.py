"""Prepare mode-3 charger START before visual alignment; DO2 timing is unchanged."""
import asyncio


def matches(vehicle):
    early=getattr(vehicle,'_mode3_early_charger',None)
    status=getattr(vehicle,'_dock_charge_status',{}) or {}
    return bool(isinstance(early,dict) and early.get('start_verified')
        and status.get('dock_mode')=='marker_charge_creep'
        and status.get('action_id')==early.get('action_id'))


async def start_before_camera(vehicle,*,action_id,remaining,diagnostics,publish):
    from .mode3_charger import _prepare_manual_bounded,stop_manual_contact_charger
    from .mode3_charger_keeper import acquire_charger_lock,_ensure_contact_charger_started_locked
    from .charge_motion import wait_robot_stopped,robot_stopped
    standstill_verified=False

    def guard():
        recovery=getattr(vehicle,'motor_recovery',None)
        if (getattr(vehicle,'_emergency',False) or getattr(vehicle,'_motor_fault_present',False)
                or getattr(recovery,'active',False) or getattr(vehicle,'_blocked',False)
                or getattr(vehicle,'_mode3_output_stop_requested',False)
                or standstill_verified and not robot_stopped(vehicle)
                or not getattr(vehicle,'_dock_charge_in_progress',False)
                or getattr(getattr(vehicle,'auto_charge',None),'_external_departure_override',False)):
            raise RuntimeError('MODE3_EARLY_CHARGER_SAFETY_STOP: 카메라 시작 전 정지/안전/출발 상태 변경')
        if remaining()<=0:
            raise RuntimeError('MODE3_EARLY_CHARGER_TIMEOUT: 카메라 시작 전 전체 제한시간 도달')

    guard()
    await wait_robot_stopped(vehicle,guard=guard,timeout_s=min(3.,max(.001,remaining())))
    standstill_verified=True
    deadline=asyncio.get_running_loop().time()+min(3.,max(.001,remaining()))
    lock=await acquire_charger_lock(vehicle,deadline,remaining,guard_override=guard)
    try:
        await _prepare_manual_bounded(vehicle,guard=guard,remaining=remaining)
        vehicle._mode3_charger_contact_baseline_seq=int(getattr(vehicle,'_charging_status_seq',0) or 0)
        vehicle._mode3_charger_contact_seen=False
        result=await _ensure_contact_charger_started_locked(vehicle,
            deadline=asyncio.get_running_loop().time()+min(3.,max(.001,remaining())),
            remaining=remaining,diagnostics=diagnostics,publish=publish,send_first=True,
            guard_override=guard)
        vehicle._mode3_early_charger=dict(action_id=str(action_id),start_verified=True)
        diagnostics['mode3_early_charger_start_verified']=True
        diagnostics['mode3_charger_start_timing']='BEFORE_CAMERA_ALIGNMENT'
        return result
    except BaseException as exc:
        # Drain any START before the normal cancellation/failure STOP.
        try:
            await stop_manual_contact_charger(vehicle,lock_held=True,timeout_s=3.,failure_cleanup=not isinstance(exc,asyncio.CancelledError))
        except Exception as cleanup:
            if hasattr(exc,'add_note'):exc.add_note(f'early charger STOP failed: {cleanup}')
        raise
    finally:
        lock.release()
