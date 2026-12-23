"""Latch an explicit charger STOP before any automatic START can follow it."""
import asyncio
from .charge_watch_log import trace

VERIFY_S=3.


@trace('WEBUI_CHARGE_STOP')
async def stop(vehicle):
    manager=vehicle.auto_charge
    manager._operator_charge_stop_verified=False
    manager._operator_charge_stop=True
    manager._auto_cycle_active=False
    manager._dock_charge_verified=False
    manager._cp_charge_started=False
    from .dock_motor_charger_hold import cancel
    cancel(vehicle,'USER_CHARGE_STOP')
    manager.record_charge_off('USER_CHARGE_STOP','사용자 충전 중단 · 자동 재시작 보류')
    from .webui import _SEER_CHARGER_TX_LOCK
    from .mode3_charger import stop_manual_contact_charger
    deadline=asyncio.get_running_loop().time()+22.
    while not _SEER_CHARGER_TX_LOCK.acquire(False):
        if asyncio.get_running_loop().time()>=deadline:raise RuntimeError('USER_CHARGE_STOP_WAIT: 시작 통신 종료 후 STOP 재확인 필요')
        await asyncio.sleep(.02)
    try:
        await stop_manual_contact_charger(vehicle,lock_held=True,timeout_s=3.)
        manager._charge_do_state=None
        await manager._set_do(manager.config.charge_do,False)
        query=getattr(vehicle.io,'query',None)
        if not callable(query):raise RuntimeError('USER_CHARGE_STOP_IO_UNCONFIRMED')
        await asyncio.wait_for(query(),timeout=1.5)
        if manager._actual_do_state(manager.config.charge_do) is not False:
            raise RuntimeError('USER_CHARGE_STOP_DO2_UNCONFIRMED')
        from .mode3_charger import _wire_call
        from .charger_app_manual import read_charger_app_status
        from .webui import _charger_status_fields,_charger_is_stopped
        deadline=asyncio.get_running_loop().time()+VERIFY_S
        stable=0
        while stable<2:
            left=deadline-asyncio.get_running_loop().time()
            if left<=0:raise RuntimeError('USER_CHARGE_STOP_UNCONFIRMED: 충전 중단 실상태 미확인')
            physical,initial=_charger_status_fields(await _wire_call(read_charger_app_status,
                manager.config.charger_ip,connect_timeout_s=min(.5,left/3),
                response_timeout_s=min(1.,left/2),total_timeout_s=left))
            stable=stable+1 if _charger_is_stopped(physical,initial) else 0
            if stable<2:await asyncio.sleep(min(.05,max(0.,deadline-asyncio.get_running_loop().time())))
    finally:_SEER_CHARGER_TX_LOCK.release()
    await manager._update_docked_signal(at_cp=manager._at_charge_cp(),task_status=manager._task_status(),
        charging=bool(getattr(vehicle,'_charging',False)))
    manager._operator_charge_stop_verified=True
    return '사용자 충전 중단 실확인 · DO2 OFF/충전 출력 중단 2회 확인 · Auto ON이면 다음 Low SOC에서 안전 확인 후 자동 재시작 · DO5 위치 감시 유지' 
