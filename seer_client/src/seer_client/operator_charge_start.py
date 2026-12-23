"""A manual START may repair an idle dock; a maintenance cycle is not motion."""
import asyncio
import time


def other_start_active(manager):
    task=getattr(manager,'_manual_charge_start_task',None)
    if task is None or task.done():return False
    try:return task is not asyncio.current_task()
    except RuntimeError:return True


def emergency_inputs(vehicle):
    return (getattr(vehicle,'_physical_emergency',None),
        getattr(vehicle,'_driver_emergency',None),getattr(vehicle,'_soft_emergency',None))


async def verify_emergency_inputs(vehicle, expected):
    reader=getattr(vehicle,'get_emergency_state',None)
    if callable(reader):
        status=await asyncio.wait_for(reader(),timeout=1.5)
        observed=tuple(status.get(name) for name in ('emergency','driver_emc','soft_emc'))
        if status.get('ret_code',0) not in (0,None) or not all(
                value is flag for value,flag in zip(observed,expected)):
            raise RuntimeError('물리 비상정지·드라이버 EMC·소프트 비상정지 실상태가 변경됐습니다')
        return
    raise RuntimeError('AMR 실시간 비상정지 상태 조회 불가')


def work_active(vehicle):
    from .dock_coordination import active
    manager=getattr(vehicle,'auto_charge',None)
    task=getattr(manager,'_dock_charge_task',None)
    manual=getattr(manager,'_manual_charge_start_task',None)
    owner=getattr(vehicle,'_mode3_output_owner',{}) or {}
    return bool(active(vehicle) or getattr(vehicle,'_dock_charge_in_progress',False)
        or getattr(vehicle,'_mode3_camera_motion_owned',False)
        or owner.get('active') is True or task is not None and not task.done()
        or manual is not None and not manual.done())


async def start(vehicle):
    manager=vehicle.auto_charge
    from .charge_feedback import soc_fresh
    from .dock_charge_policy import soc_control_enabled
    if work_active(vehicle):raise RuntimeError('실제 도킹/충전 준비 작업 실행 중 · 완료/중단 후 다시 요청하세요')
    if manager._external_departure_override or manager._charger_cp_departure_requested:
        raise RuntimeError('충전 위치 출발 준비 중 · 이동 요청이 해제되고 AMR이 정지하면 수동 충전을 시작할 수 있습니다')
    emergency=emergency_inputs(vehicle) if getattr(vehicle,'_emergency',False) else None
    if (getattr(getattr(vehicle,'motor_recovery',None),'active',False)
            or not vehicle.is_connected()
            or emergency is not None and (not all(type(value) is bool for value in emergency) or not any(emergency))
            or (getattr(vehicle,'_motor_fault_present',False) and emergency is None)
            or getattr(vehicle,'_blocked',False)):
        raise RuntimeError('AMR 연결/안전/모터 복구 상태 확인 필요 · 수동 START 보류')
    if not manager._at_charge_cp() or not manager._robot_stopped() or manager._task_status() not in {0,4,5,6}:
        raise RuntimeError('설정된 충전 CP 위치와 실제 정지 확인 필요 · 이동 없이 충전 요청 대기')
    if soc_control_enabled(vehicle) and not soc_fresh(vehicle):raise RuntimeError('최신 SOC 미확인 · 수동 START 보류')
    if soc_control_enabled(vehicle) and float(vehicle._battery) >= manager.config.high_soc:
        raise RuntimeError('현재 SOC가 High SOC 이상입니다 · 수동 START 보류')
    # This explicit START supersedes only a previous operator charge STOP.
    # Live docking and departure ownership were checked before clearing it.
    owner=asyncio.current_task()
    manager._manual_charge_start_task=owner
    try:
        manager._operator_charge_stop=False
        manager._operator_charge_stop_verified=False
        vehicle._mode3_output_stop_requested=False
        from .verified_charge_keep import tick
        result={}
        async def repair():
            if emergency is not None:await verify_emergency_inputs(vehicle,emergency)
            # This preflight has verified fresh SOC below High. Supersede the
            # previous automatic-cycle latch for this explicit START only.
            previous_high_stop = getattr(manager, '_high_soc_stop_latched', False)
            manager._high_soc_stop_latched = False
            accepted = False
            try:
                await tick(manager,force_start=True,manual_request=True,manual_emergency=emergency)
                report=getattr(manager,'_charge_keep_diagnostic',{}) or {}
                if report.get('state') not in {'START_REQUESTED','CHARGING'}:
                    raise RuntimeError(report.get('message','충전 START 미전송 · 실상태 확인 필요'))
                accepted = True
            finally:
                if previous_high_stop and not accepted:
                    manager._high_soc_stop_latched = True
            manager._begin_charge_cycle()
            manager._cp_charge_started=True
            manager._operator_charge_emergency_inputs=emergency
            manager._auto_cycle_active=True
            manager._cp_charge_sample_seq=int(getattr(vehicle,'_charging_status_seq',0) or 0)
            manager._cp_charge_retry_at=time.monotonic()+30.
            manager._set_decision_reason(report['message'])
            manager.start()
            if report['state'] == 'CHARGING':
                try:
                    await manager._update_docked_signal(at_cp=True, task_status=manager._task_status(), charging=True)
                except (OSError, RuntimeError, ValueError) as exc:
                    report['message'] += f' · DO5 반영 실패 · 다음 감시에서 재확인 ({exc})'
                    manager._set_decision_reason(report['message'])
            result['message']=report['message']
            # SQL followers use the existing CP confirmation path. A START ACK
            # alone must never become their Dock Complete result.
            return None
        from .dock_coordination import run
        await run(vehicle,source='WEBUI_CHARGE_START',mode=manager.config.dock_charge_mode,
            action_id='manual-charge-repair',operation=repair,kind='CP_CHARGE')
        return result['message']
    finally:
        if getattr(manager,'_manual_charge_start_task',None) is owner:manager._manual_charge_start_task=None
