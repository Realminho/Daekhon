"""Mode-6 return confirmed -> DO2 ON -> charger START -> final camera approach."""
import asyncio
from collections.abc import Mapping


def matches(vehicle):
    power=getattr(vehicle,'_mode6_entry_power',None)
    status=getattr(vehicle,'_dock_charge_status',{}) or {}
    return bool(isinstance(power,dict) and power.get('start_verified')
        and status.get('dock_mode')=='marker_reapproach'
        and status.get('action_id')==power.get('action_id'))


async def prepare(vehicle,*,action_id,remaining,diagnostics,publish):
    from .mode3_output_guard import arm_mode3_output,mode6_return_ready
    from .charge_motion import wait_robot_stopped
    from .motor_recovery_outputs import read_outputs
    from .mode3_charger import start_manual_contact_charger,stop_manual_contact_charger

    def guard():
        if (not mode6_return_ready(vehicle,action_id) or getattr(vehicle,'_emergency',False)
                or getattr(vehicle,'_motor_fault_present',False)
                or getattr(getattr(vehicle,'motor_recovery',None),'active',False)
                or getattr(vehicle,'_blocked',False) or getattr(vehicle,'_mode3_output_stop_requested',False)
                or getattr(getattr(vehicle,'auto_charge',None),'_external_departure_override',False)):
            raise RuntimeError('MODE6_ENTRY_POWER_SAFETY_STOP: 복귀 확인/정지/안전/출발 상태 변경')
        if remaining()<=0:raise RuntimeError('MODE6_TIMEOUT: 2차 시작 전 전원 준비 제한시간 도달')

    guard()
    await wait_robot_stopped(vehicle,guard=guard,timeout_s=min(3.,max(.001,remaining())))
    arm_mode3_output(vehicle,action_id,mode6_entry=True)
    deadline=asyncio.get_running_loop().time()+min(3.,max(.001,remaining()))
    publish('running','MODE6_ENTRY_DO2_ON','6번 복귀 확인 · 2차 도킹 시작 전 DO2 ON 실출력 확인')
    await vehicle.io.set_do(2,True)
    async def confirm():
        guard()
        result=await asyncio.wait_for(vehicle.io.query(),timeout=min(3.,max(.001,remaining())))
        guard()
        if not isinstance(result,Mapping) or result.get('ret_code',0) not in (0,None):
            raise RuntimeError('MODE6_ENTRY_DO2_FEEDBACK_FAILED: DO2 조회 응답 오류')
        return read_outputs(result).get(2) is True
    while not await confirm():
        if asyncio.get_running_loop().time()>=deadline:
            raise RuntimeError('MODE6_ENTRY_DO2_UNCONFIRMED: 3초 내 DO2 ON 실출력 미확인')
        await vehicle.io.set_do(2,True)
        await asyncio.sleep(.05)
    diagnostics['mode6_entry_do2_verified']=True
    publish('running','MODE6_ENTRY_CHARGER_START','6번 DO2 ON 확인 · 2차 도킹 시작 전 충전기 MANUAL/START 확인')
    try:
        result=await start_manual_contact_charger(vehicle,confirm_do2=confirm,verify_start=True,
            remaining=remaining,diagnostics=diagnostics,publish=publish)
        if not result.get('start_verified'):
            raise RuntimeError('MODE6_ENTRY_START_UNCONFIRMED: 충전기 START 확인 실패 · 2차 카메라 도킹 시작 금지')
        vehicle._mode6_entry_power=dict(action_id=str(action_id),start_verified=True)
        diagnostics['mode6_entry_charger_start_verified']=True
        diagnostics['mode6_power_timing']='BEFORE_FINAL_CAMERA_DOCK'
        guard()
        return result
    except BaseException as exc:
        if isinstance(exc,asyncio.CancelledError):
            from .dock_motor_charger_hold import cancel
            cancel(vehicle,'사용자 취소')
        try:
            await stop_manual_contact_charger(vehicle,timeout_s=3.,failure_cleanup=not isinstance(exc,asyncio.CancelledError))
        except Exception as cleanup:
            if hasattr(exc,'add_note'):exc.add_note(f'mode6 entry charger STOP failed: {cleanup}')
        raise
