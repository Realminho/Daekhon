"""Join an existing CP start without running a second camera/charger preparation."""
import asyncio
import math
from .mode3_charger import _wire_call


async def confirm(manager, timeout_s=3.):
    from .charger_app_manual import read_charger_app_status
    deadline = asyncio.get_running_loop().time() + min(10., max(.1, timeout_s))
    def safe():
        from .dock_charge_policy import attempt_active
        if not attempt_active(manager.client):return manager._cp_charge_safe()
        c=manager.client
        return (c.is_connected() and manager._at_charge_cp() and manager._robot_stopped()
            and manager._task_status() not in {1,2,3} and not getattr(c,'_emergency',False)
            and not getattr(c,'_blocked',False) and not getattr(c,'_motor_fault_present',False)
            and not getattr(getattr(c,'motor_recovery',None),'active',False)
            and not manager._external_departure_override and not manager._charger_cp_departure_requested
            and not getattr(manager,'_operator_charge_stop',False))
    while True:
        if not safe() or getattr(manager.client, '_mode3_output_stop_requested', False):
            raise RuntimeError('CP_CHARGE_JOIN_ABORTED: 충전 위치/안전/출발/종료 조건 변경')
        left = deadline - asyncio.get_running_loop().time()
        if left <= 0.: raise RuntimeError('CP_CHARGE_JOIN_UNCONFIRMED: 실제 CP 충전 확인 대기')
        await asyncio.wait_for(manager.client.io.query(),timeout=min(1.5,left))
        if not safe():raise RuntimeError('CP_CHARGE_JOIN_ABORTED')
        left=deadline-asyncio.get_running_loop().time()
        if left<=0.:raise RuntimeError('CP_CHARGE_JOIN_UNCONFIRMED: 실제 CP 충전 확인 대기')
        physical = await _wire_call(read_charger_app_status, manager.config.charger_ip,
            connect_timeout_s=min(.5, left/3), response_timeout_s=min(1., left/2), total_timeout_s=left)
        if not safe(): raise RuntimeError('CP_CHARGE_JOIN_ABORTED')
        status = physical.get('status') or {}
        from .charge_feedback import read_charging
        left=deadline-asyncio.get_running_loop().time()
        if left<=0.:raise RuntimeError('CP_CHARGE_JOIN_UNCONFIRMED: 실제 CP 충전 확인 대기')
        charging=await asyncio.wait_for(read_charging(manager.client),timeout=min(1.5,left))
        if not safe():raise RuntimeError('CP_CHARGE_JOIN_ABORTED')
        try: current = float(status.get('output_current'))
        except (TypeError, ValueError): current = float('nan')
        if (charging is True and physical.get('read_success') and status.get('is_manual') is True
                and math.isfinite(current) and current > .3 and manager._actual_do_state(2) is True):
            return 'cp_charge 완료: 실제 충전 확인 · DO2 ON · 카메라 도킹 생략'
        await asyncio.sleep(min(.1, max(0., deadline - asyncio.get_running_loop().time())))
