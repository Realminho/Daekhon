"""ChargerApp MANUAL/START for mode-3 contact entry, without a CP-location gate."""
from __future__ import annotations

import asyncio
from typing import Callable, Awaitable

from .charge_motion import robot_stopped, motion_detail, wait_robot_stopped


async def _wire_call(function, *args, **kwargs):
    # Cancelling to_thread does not cancel its TCP operation. Drain one issued
    # operation before cleanup so a late START cannot arrive after STOP.
    task = asyncio.create_task(asyncio.to_thread(function, *args, **kwargs))
    try:
        return await asyncio.shield(task)
    except asyncio.CancelledError:
        while not task.done():
            try:
                await asyncio.shield(task)
            except asyncio.CancelledError:
                continue
            except Exception:
                break
        if task.done() and not task.cancelled():
            task.exception()  # Consume a failed wire result before propagating cancellation.
        raise


def _charger_ip(vehicle):
    config = getattr(getattr(vehicle, "auto_charge", None), "config", None)
    ip = str(getattr(config, "charger_ip", "") or "").strip()
    if not ip:
        raise RuntimeError("MODE3_CHARGER_IP_MISSING: 충전기 IP 미등록 · 수동 충전 시작 불가")
    return ip


async def stop_manual_contact_charger(vehicle, *, lock_held=False, timeout_s=None, failure_cleanup=False):
    from .dock_motor_charger_hold import retain_on_motor_fault
    if failure_cleanup and retain_on_motor_fault(vehicle):
        return {'ignored':True,'reason':'DOCK_MOTOR_0X2000_CHARGER_START_RETAINED'}
    from .dock_motor_charger_hold import cancel
    cancel(vehicle,'충전 중단 요청' if not failure_cleanup else '충전 유지 조건 불일치 · 실패 정리')
    from .charger_app_manual import send_charger_control
    from .webui import _SEER_CHARGER_TX_LOCK
    if not lock_held and not _SEER_CHARGER_TX_LOCK.acquire(blocking=False):
        raise RuntimeError("MODE3_CHARGER_BUSY: 다른 충전기 제어 요청 진행 중 · STOP 미전송")
    try:
        if timeout_s is not None:
            from .mode3_charger_keeper import wire_budget
            budget = wire_budget(asyncio.get_running_loop().time() + min(3., float(timeout_s)))
        else:
            budget = dict(connect_timeout_s=10.0, response_timeout_s=10.0)
        manager=getattr(vehicle,'auto_charge',None)
        if callable(getattr(manager,'record_charge_off',None)):
            manager.record_charge_off('DOCK_CHARGER_FAILURE_CLEANUP' if failure_cleanup else 'DOCK_CHARGER_STOP_REQUEST',
                '도킹 충전기 STOP 전송 · '+('실패 정리' if failure_cleanup else '명시적 충전 중단 요청'))
        result = await _wire_call(send_charger_control, _charger_ip(vehicle), "stop_charge",
            protocol="rbk16", message_type=1001, manual_mode_for_stop=True,
            **budget)
    finally:
        if not lock_held:
            _SEER_CHARGER_TX_LOCK.release()
    if not result.get("acknowledged"):
        raise RuntimeError("MODE3_CHARGER_STOP_REJECTED: 충전 중단 명령 미수락")


async def _read_status_until(ip, *, deadline, guard, remaining, predicate, required, code):
    from .charger_app_manual import read_charger_app_status
    from .mode3_charger_keeper import wire_budget
    from .webui import ChargerSequenceBlocked, _charger_status_fields

    loop = asyncio.get_running_loop()
    stable = attempts = 0
    last = '조회 시간 없음'
    while True:
        guard()
        try:
            budget = wire_budget(deadline, remaining)
        except RuntimeError as exc:
            raise RuntimeError(
                f'{code}: 3초 내 19106 getStatus 실상태 미확인 · 조회 {attempts}회 · {last}'
            ) from exc
        attempts += 1
        try:
            payload = await _wire_call(read_charger_app_status, ip, **budget)
            guard()
            physical, initial = _charger_status_fields(payload)
            stable = stable + 1 if predicate(physical, initial) else 0
            if stable >= required:
                return physical, initial
            last = (f'is_manual={physical.get("is_manual")} current={physical.get("output_current")} '
                    f'mode={physical.get("charging_mode")}')
        except (OSError, ValueError, ChargerSequenceBlocked) as exc:
            stable = 0
            last = f'{type(exc).__name__}: {exc or "응답 없음"}'
        await asyncio.sleep(min(.10, max(0., deadline - loop.time())))


async def _prepare_manual_bounded(vehicle, *, guard, remaining=None):
    """Finite camera mode: STOP and MANUAL each have one three-second phase."""
    from .charger_app_manual import send_charger_control
    from .mode3_charger_keeper import wire_budget
    from .webui import _charger_is_stopped
    loop = asyncio.get_running_loop()
    ip = _charger_ip(vehicle)

    async def send(action, deadline):
        guard()
        try:
            await _wire_call(send_charger_control, ip, action,
                protocol='rbk16', message_type=1001, manual_mode_for_stop=True,
                **wire_budget(deadline, remaining))
        except (OSError, TimeoutError, ValueError):
            # Lost ACK is resolved by the live physical readback below.
            pass
        guard()

    async def read_until(deadline, predicate, required, code):
        return await _read_status_until(ip, deadline=deadline, guard=guard, remaining=remaining,
                                        predicate=predicate, required=required, code=code)

    physical, initial = await read_until(loop.time() + 3., lambda p, i: True, 1,
                                        'MODE3_CHARGER_STATUS_UNVERIFIED')
    if physical.get('is_manual') is not True or not _charger_is_stopped(physical, initial):
        deadline = loop.time() + 3.
        await send('stop_charge', deadline)
        await read_until(deadline, _charger_is_stopped, 2, 'MODE3_CHARGER_STOP_UNVERIFIED')
        deadline = loop.time() + 3.
        await send('manual_mode', deadline)
    else:
        deadline = loop.time() + 3.
    await read_until(deadline, lambda p, i: p.get('is_manual') is True, 1,
                     'MODE3_CHARGER_MANUAL_UNVERIFIED')


async def start_manual_contact_charger(vehicle, *, confirm_do2: Callable[[], Awaitable[bool]],
                                       verify_start=False, remaining=None,
                                       diagnostics=None, publish=None):
    from .charger_app_manual import read_charger_app_status, send_charger_control
    from .webui import _SEER_CHARGER_TX_LOCK, _charger_status_fields, _charger_is_stopped

    ip = _charger_ip(vehicle)

    def operation(name):
        if diagnostics is not None:
            diagnostics['operation'] = name

    def guard(*, check_motion=True):
        from .high_soc_watch import guard_start
        guard_start(vehicle)
        manager = getattr(vehicle, "auto_charge", None)
        reasons = []
        if getattr(vehicle, '_emergency', False): reasons.append('EMERGENCY: 비상정지')
        if getattr(vehicle, '_blocked', False): reasons.append('BLOCKED: ' + str(getattr(vehicle, '_block_reason', '') or '장애물/안전 차단'))
        if getattr(vehicle, '_mode3_output_stop_requested', False): reasons.append('OPERATOR_STOP: 사용자 정지 요청')
        if not getattr(vehicle, '_dock_charge_in_progress', False): reasons.append('DOCK_NOT_ACTIVE: 도킹 세션 종료')
        from .mode3_output_guard import mode6_return_ready,mode3_output_owned
        mode6_entry=mode3_output_owned(vehicle) and mode6_return_ready(vehicle)
        if not (getattr(vehicle, '_dock_charge_camera_aligned', False) or mode6_entry): reasons.append('PASS_NOT_CONFIRMED: 정렬 PASS 해제')
        if getattr(manager, '_external_departure_override', False): reasons.append('EXTERNAL_DEPARTURE: 외부 출발 요청')
        if check_motion and not robot_stopped(vehicle): reasons.append('MOVING: ' + motion_detail(vehicle))
        if reasons:
            raise RuntimeError('MODE3_CHARGER_SAFETY_STOP: ' + ' / '.join(reasons))

    async def command(action):
        guard()
        if action=='start_charge':
            from .dock_motor_charger_hold import note_start
            note_start(vehicle)
        result = await _wire_call(send_charger_control, ip, action,
            protocol="rbk16", message_type=1001, manual_mode_for_stop=True,
            connect_timeout_s=10.0, response_timeout_s=10.0)
        guard()
        if not result.get("acknowledged"):
            raise RuntimeError(f"MODE3_CHARGER_COMMAND_REJECTED: {action} 미수락")
        return result

    async def read():
        guard()
        result = await _wire_call(read_charger_app_status, ip,
            connect_timeout_s=10.0, response_timeout_s=10.0)
        guard()
        return _charger_status_fields(result)

    try:
        stop_timeout = 3. if remaining is None else max(.001, min(3., float(remaining())))
        operation('CONTACT_STANDSTILL/API1005')
        await wait_robot_stopped(vehicle, guard=lambda: guard(check_motion=False), timeout_s=stop_timeout)
    except RuntimeError as exc:
        if str(exc).startswith('MODE3_CHARGER_'):
            raise
        raise RuntimeError('MODE3_CHARGER_SAFETY_STOP: ' + str(exc)) from exc
    guard()
    operation('DO2_FEEDBACK/API1013')
    if not await confirm_do2():
        raise RuntimeError("MODE3_CHARGER_DO2_OFF: DO2 ON 실출력 미확인")
    guard()
    operation('CHARGER_LOCK')
    if verify_start:
        from .mode3_charger_keeper import acquire_charger_lock
        await acquire_charger_lock(vehicle, asyncio.get_running_loop().time() + 3., remaining)
    elif not _SEER_CHARGER_TX_LOCK.acquire(blocking=False):
        raise RuntimeError("MODE3_CHARGER_BUSY: 다른 충전기 제어 요청 진행 중")
    try:
        if verify_start:
            from .mode3_early_charger import matches as early_start_matches
            from .mode6_entry_charge import matches as mode6_power_matches
            reuse_early = False
            if early_start_matches(vehicle) or mode6_power_matches(vehicle):
                operation('CHARGER_EARLY_STATUS/19106')
                physical, _ = await _read_status_until(
                    ip, deadline=asyncio.get_running_loop().time() + 3.,
                    guard=guard, remaining=remaining,
                    predicate=lambda p, _: type(p.get('is_manual')) is bool,
                    required=1, code='MODE3_CHARGER_EARLY_STATUS_UNVERIFIED')
                reuse_early = physical['is_manual'] is True
            if not reuse_early:
                operation('CHARGER_PREPARE/API1001+19106')
                await _prepare_manual_bounded(vehicle, guard=guard, remaining=remaining)
            operation('DO2_FEEDBACK/API1013')
            if not await confirm_do2():
                raise RuntimeError('MODE3_CHARGER_DO2_OFF: START 직전 DO2 OFF')
            guard()
            baseline = int(getattr(vehicle, '_charging_status_seq', 0) or 0)
            vehicle._mode3_charger_contact_baseline_seq = baseline
            vehicle._mode3_charger_contact_seen = False
            if diagnostics is not None:
                diagnostics.update(charger_start_acknowledged=bool(reuse_early and diagnostics.get('charger_start_acknowledged')),
                                   charger_start_verified=False,
                                   charger_start_attempts=int(diagnostics.get('charger_start_attempts',0)) if reuse_early else 0,
                                   charger_start_last_error='')
            from .mode3_charger_keeper import _ensure_contact_charger_started_locked
            operation('CHARGER_START/API1001+19106')
            result = await _ensure_contact_charger_started_locked(vehicle,
                deadline=asyncio.get_running_loop().time() + 3., remaining=remaining,
                diagnostics=diagnostics, publish=publish, send_first=not reuse_early)
            return dict(result, manual_mode_verified=True, charging_baseline_seq=baseline)
        operation('CHARGER_PREPARE/API1001+19106')
        physical, initial = await read()
        if physical.get("is_manual") is not True or not _charger_is_stopped(physical, initial):
            await command("stop_charge")
            stable = 0
            for _ in range(20):
                physical, initial = await read()
                stable = stable + 1 if _charger_is_stopped(physical, initial) else 0
                if stable >= 2:
                    break
                await asyncio.sleep(.4)
            else:
                raise RuntimeError("MODE3_CHARGER_STOP_UNVERIFIED: 정지 실상태 연속 2회 미확인")
            await command("manual_mode")
        for attempt in range(8):
            physical, _ = await read()
            if physical.get("is_manual") is True:
                break
            if attempt < 7:
                await asyncio.sleep(.4)
        else:
            raise RuntimeError("MODE3_CHARGER_MANUAL_UNVERIFIED: 수동 모드 실상태 미확인")
        operation('DO2_FEEDBACK/API1013')
        if not await confirm_do2():
            raise RuntimeError("MODE3_CHARGER_DO2_OFF: START 직전 DO2 OFF")
        baseline = int(getattr(vehicle, "_charging_status_seq", 0) or 0)
        operation('CHARGER_START/API1001')
        await command("start_charge")
        return {"manual_mode_verified": True, "start_acknowledged": True,
                "charging_baseline_seq": baseline}
    except BaseException as exc:
        if isinstance(exc,asyncio.CancelledError):
            from .dock_motor_charger_hold import cancel
            cancel(vehicle,'사용자 취소')
        # No AUTO here: incomplete docking stops charging and releases DO2 in
        # the owning dock_charge cleanup. Any issued START is already drained.
        try:
            await stop_manual_contact_charger(vehicle, lock_held=True, timeout_s=3. if verify_start else None, failure_cleanup=True)
        except Exception as stop_exc:
            if hasattr(exc, "add_note"):
                exc.add_note(f"mode3 charger cleanup STOP failed: {stop_exc}")
        raise
    finally:
        _SEER_CHARGER_TX_LOCK.release()

