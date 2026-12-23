"""Watch current charging after docking; a START flag is not charge feedback."""
import asyncio
import math
import time
from .charge_feedback import soc_fresh, read_charging
from .mode3_charger import _wire_call

CHECK_INTERVAL_S=2.
LOSS_GRACE_S=5.
RETRY_INTERVAL_S=10.
EMC_DO2_CONFIRM_S=3.
NO_OUTPUT_RESET_GRACE_S = 15.
NO_OUTPUT_RESET_INTERVAL_S = 60.
LONG_COMM_FAULT_S = 60.
LONG_CHARGE_FAULT_S = 60.
MAX_RESET_INTERVAL_S = 300.
STATUS_RETRY_MIN_S = 5.
STATUS_RETRY_MAX_S = 30.
MANUAL_MODE_PROOF_MAX_AGE_S = 60.
MAX_FALLBACK_STARTS = 3


class ChargeKeepPaused(RuntimeError):pass


class ChargerStatusUnverified(RuntimeError):
    pass


def recent_manual_mode(manager):
    """A START with no new getStatus may reuse recent feedback for this charger."""
    ip = manager.config.charger_ip
    cached = getattr(manager, '_charge_keep_mode_readback', None)
    observed = getattr(manager, '_charge_charger_feedback', {}) or {}
    if observed.get('charger_ip') == ip and (cached is None or observed['monotonic'] > cached[1]):
        cached = ip, observed['monotonic'], observed.get('status', {}).get('is_manual')
    if cached is None or cached[0] != ip or cached[2] is not True:
        return False
    control = getattr(manager, '_charge_last_control', {}) or {}
    changed = control.get('action') in {'automatic_mode', 'manual_mode', 'stop_charge'}
    return (0. <= time.monotonic() - cached[1] <= MANUAL_MODE_PROOF_MAX_AGE_S
        and not (changed and control.get('monotonic', 0.) >= cached[1]))


def has_output(physical):
    try:current=float(physical.get('output_current'))
    except (TypeError,ValueError):return False
    return math.isfinite(current) and current>.3


def _manual_without_output(physical, charging):
    raw_current = physical.get('output_current')
    if (charging is not False or physical.get('is_manual') is not True
            or type(raw_current) is bool):
        return False
    try:
        current = float(raw_current)
    except (TypeError, ValueError, OverflowError):
        return False
    return math.isfinite(current) and abs(current) <= .3


def _manual_start_without_output(physical, initial, charging):
    # Match the observed starting state. A mode label alone cannot authorize STOP.
    return (_manual_without_output(physical, charging)
        and physical.get('charging_mode') == 'MANUAL_ELECTRODE_CHARGING'
        and physical.get('equipment_status') == 'RUNNING'
        and initial.get('start_charging') is True)


async def tick(manager, *, force_start=False, manual_request=False, manual_emergency=None,
               stationary_emc=None, cp_cycle_restart=False):
    c=manager.client
    report=dict(state='CHECKING',checked_at=time.time(),restart_count=getattr(manager,'_charge_keep_restarts',0))
    completed_dock = manager._dock_charge_verified
    rearming = cp_cycle_restart

    def guard():
        from .high_soc_watch import restart_blocked
        from .dock_charge_policy import maintaining,attempt_active,soc_control_enabled
        from .dock_coordination import active
        from .operator_charge_start import emergency_inputs
        flight=active(c)
        own_manual=bool(manual_request and flight and flight['task'] is asyncio.current_task()
            and (getattr(c,'_dock_flight_status',{}) or {}).get('kind')=='CP_CHARGE')
        if stationary_emc is not None or cp_cycle_restart:
            reason=manager._cp_charge_block_reason(stationary_emc=stationary_emc)
            if reason:raise RuntimeError('CHARGE_KEEP_ABORTED: '+reason)
        if cp_cycle_restart:
            from .vda_position import state_sample
            vda = state_sample(c)
            if (vda is None or vda.get('driving') is not False
                    or str(vda.get('last_node_id') or '').strip().casefold() != manager.config.charge_cp.strip().casefold()):
                raise ChargeKeepPaused('Low SOC 직접 재시작 · VDA 충전 위치 재확인 대기')
            if float(c._battery) > manager.config.low_soc:
                raise ChargeKeepPaused('SOC가 Low를 넘었습니다 · 기존 충전 복구로 전환')
        approved_emergency=stationary_emc is not None or (own_manual and manual_emergency is not None and manual_emergency==emergency_inputs(c))
        if (getattr(getattr(c,'motor_recovery',None),'active',False) or attempt_active(c)
                or getattr(c,'_dock_charge_in_progress',False) or (flight and not own_manual)
                or getattr(c,'_mode3_camera_motion_owned',False)):
            raise ChargeKeepPaused('도킹/모터 복구 소유 중 · 완료 후 충전 감시 재개')
        if soc_control_enabled(c) and not soc_fresh(c):raise ChargeKeepPaused('최신 SOC 대기 · 새 START 보류')
        if manual_request and manager._task_status() in {1,2,3}:
            raise RuntimeError('CHARGE_KEEP_ABORTED: 수동 START 확인 중 새 주행 작업 수신')
        if (manual_request or not manager._dock_charge_verified) and (not manager._at_charge_cp() or not manager._robot_stopped()
                or manager._task_status() in {1,2,3}):
            raise ChargeKeepPaused('직접 충전 CP 위치/정지 재확인 대기')
        if (not (manual_request or stationary_emc is not None) and not ((manager.config.enabled or maintaining(c))
                    and (manager._dock_charge_verified or getattr(manager,'_cp_charge_started',False)))
                or getattr(manager,'_operator_charge_stop',False)
                or soc_control_enabled(c) and float(c._battery)>=manager.config.high_soc or restart_blocked(c)
                or manager._external_departure_override or manager._charger_cp_departure_requested
                or not c.is_connected() or getattr(c,'_blocked',False)
                or ((getattr(c,'_motor_fault_present',False) or getattr(c,'_emergency',False)) and not approved_emergency)
                or getattr(c,'_mode3_output_stop_requested',False)):
            raise RuntimeError('CHARGE_KEEP_ABORTED: 정상 종료/안전/출발 조건 변경')
        if completed_dock and rearming:
            from .postdock_motion import charge_rearm_block_reason
            reason = charge_rearm_block_reason(manager)
            if reason:
                raise ChargeKeepPaused('DO2 ON/충전 START 보류 · ' + reason)
    now=time.monotonic()
    if not (force_start or cp_cycle_restart) and now<getattr(manager,'_charge_keep_at',0.):return
    retry_at = getattr(manager, '_charge_keep_charger_read_at', 0.)
    backing_off = not force_start and now < retry_at
    if backing_off:
        # Keep checking the AMR's actual DO2 while the charger TCP link retries.
        report.update(getattr(manager, '_charge_keep_diagnostic', {}) or {})
    manager._charge_keep_at=now+CHECK_INTERVAL_S
    manager._charge_keep_diagnostic=report
    from .webui import ChargerSequenceBlocked, _SEER_CHARGER_TX_LOCK, _charger_status_fields, _charger_is_stopped
    if not _SEER_CHARGER_TX_LOCK.acquire(False):
        report.update(state='WAIT_CHARGER_LOCK',message='충전 제어 통신 사용 중 · 다음 감시에서 재확인')
        manager._charge_keep_status=report['message']
        from .charge_watch_log import observation
        observation(manager,report)
        return
    start_issued=False
    try:
        guard()
        from .high_soc_watch import _query_output
        actual=await _query_output(manager);guard()
        report['do2']=actual
        emergency=stationary_emc if stationary_emc is not None else manual_emergency
        if emergency is not None:
            from .operator_charge_start import verify_emergency_inputs
            from .charge_motion import wait_robot_stopped
            if actual is False:
                await wait_robot_stopped(c,guard=guard)
            await verify_emergency_inputs(c,emergency);guard()
        off=actual is False
        if off:
            rearming = True
            guard()
            if stationary_emc is not None and now<getattr(manager,'_emc_do2_retry_at',0.):
                raise ChargeKeepPaused('DO2 ON 요청 후 실제 DO2 OFF · 충전기 START 미전송 · 재확인 대기')
            if stationary_emc is not None:
                manager._emc_do2_retry_at=now+RETRY_INTERVAL_S
            manager._charge_do_state=None
            reply = await manager._set_do(manager.config.charge_do,True)
            if isinstance(reply, dict) and reply.get('reason') == 'POST_DOCK_DO2_ON_HELD':
                raise ChargeKeepPaused(reply['err_msg'])
            actual=await _query_output(manager);guard()
            if emergency is not None and actual is not True:
                deadline=asyncio.get_running_loop().time()+EMC_DO2_CONFIRM_S
                while actual is not True and asyncio.get_running_loop().time()<deadline:
                    await asyncio.sleep(.1);guard()
                    actual=await _query_output(manager);guard()
                report['do2']=actual
                if actual is not True:
                    state='OFF' if actual is False else '미확인'
                    raise ChargeKeepPaused(f'DO2 ON 요청 후 실제 DO2 {state} · 충전기 START 미전송')
        report['do2']=actual
        if report['do2'] is not True:raise ChargeKeepPaused('DO2 ON 실출력 미확인 · START 보류')
        if backing_off:
            report.update(state='WAIT_CHARGER_STATUS', charger=None,
                message=f'충전기 통신 복구 대기 · {max(0., retry_at-time.monotonic()):.0f}초 후 재조회')
            return
        if not manager.config.charger_ip:raise ChargeKeepPaused('충전기 IP 미등록')
        from .charger_app_manual import send_charger_control,read_charger_app_status
        async def wire(function,*args):
            guard()
            result=await _wire_call(function,manager.config.charger_ip,*args,
                connect_timeout_s=.5,response_timeout_s=1.,total_timeout_s=2.)
            guard();return result

        async def read_status():
            response = None
            try:
                failed_at = getattr(manager, '_charge_keep_charger_failed_since', None)
                if failed_at is not None and time.monotonic()-failed_at >= LONG_COMM_FAULT_S:
                    # A bounded, longer read-only probe tolerates a slow TCP
                    # handshake/reply without extending START/STOP deadlines.
                    guard()
                    response = await _wire_call(read_charger_app_status,manager.config.charger_ip,
                        connect_timeout_s=1.,response_timeout_s=2.,total_timeout_s=3.)
                    guard()
                else:
                    response = await wire(read_charger_app_status)
                readings = _charger_status_fields(response)
            except (OSError, EOFError, ValueError, ChargerSequenceBlocked) as exc:
                detail = (response.get('detail') or response.get('response_stage')) if isinstance(response, dict) else None
                raise ChargerStatusUnverified(detail or str(exc) or type(exc).__name__) from exc
            manager._charge_keep_mode_readback = manager.config.charger_ip, time.monotonic(), readings[0].get('is_manual')
            previous_failure = getattr(manager, '_charge_keep_charger_failed_since', None)
            if previous_failure is not None:
                from .charge_watch_log import record
                # A real reply, not just connect(), ends the communication incident.
                record(c, 'CHARGER_COMM_RECOVERED', dict(elapsed_s=round(time.monotonic()-previous_failure,1),
                    message='19106 새 상태 응답 확인 · 안전조건 재확인 후 충전 복구'))
                manager._charge_keep_retry_at = min(getattr(manager, '_charge_keep_retry_at', 0.), now)
            manager._charge_keep_charger_read_at = 0.
            manager._charge_keep_charger_retry_delay = 0.
            manager._charge_keep_charger_failed_since = None
            manager._charge_keep_charger_failures = 0
            manager._charge_keep_fallback_starts = 0
            return readings

        try:
            physical, initial = await read_status()
        except ChargerStatusUnverified as status_error:
            # A separate setControl connection can work when getStatus fails.
            # Reuse verified MANUAL mode, never combine an unverified mode switch
            # with automatic START. Keep the same CP and output interlocks.
            fallback_count = getattr(manager, '_charge_keep_fallback_starts', 0)
            if (force_start or not recent_manual_mode(manager) or now < getattr(manager, '_charge_keep_retry_at', 0.)
                    or fallback_count >= MAX_FALLBACK_STARTS):
                raise
            rearming = True
            guard()
            try:
                charging = await read_charging(c)
                actual = await _query_output(manager)
                if stationary_emc is not None:
                    await verify_emergency_inputs(c, stationary_emc)
            except (OSError, RuntimeError, ValueError) as exc:
                raise ChargerStatusUnverified(f'{status_error} · AMR 실상태 재확인 실패 · {exc}') from exc
            guard()
            report.update(do2=actual, amr_charging=charging)
            if actual is not True or charging is not False or not recent_manual_mode(manager):
                raise
            manager._charge_keep_retry_at = now + RETRY_INTERVAL_S
            manager._charge_keep_fallback_starts = fallback_count + 1
            from .charge_watch_log import record
            report['fallback'] = 'START_WITH_RECENT_MANUAL'
            record(c, 'CHARGER_START_FALLBACK', dict(attempt=fallback_count + 1,
                message='getStatus 실패 · 최근 수동 모드, DO2 ON, AMR 충전 OFF 확인 · 별도 연결로 START 시도'))
            start_issued = True
            try:
                result = await wire(send_charger_control, 'start_charge')
            except (OSError, EOFError, ValueError) as exc:
                raise ChargerStatusUnverified(f'{status_error} · START 연결/응답 실패 · {exc}') from exc
            if not result.get('acknowledged'):
                raise ChargerStatusUnverified(f'{status_error} · 별도 START 요청 수락 미확인')
            manager._charge_keep_restarts = getattr(manager, '_charge_keep_restarts', 0) + 1
            report.update(start_acknowledged=True, restart_count=manager._charge_keep_restarts, last_start_at=time.time())
            raise ChargerStatusUnverified(f'{status_error} · 별도 START 수락 · 실제 충전 확인 대기')
        report['charger']=physical
        try:charging=await read_charging(c)
        except Exception as exc:
            charging=None;report['amr_read_error']=str(exc) or type(exc).__name__
        guard();report['amr_charging']=charging
        output=has_output(physical)
        stopped=_charger_is_stopped(physical,initial)
        reset_due = False
        if not (force_start or off) and _manual_without_output(physical, charging):
            no_output_since = getattr(manager, '_charge_keep_no_output_since', None)
            last_sample = getattr(manager, '_charge_keep_no_output_seen_at', -math.inf)
            if no_output_since is None or now - last_sample > LOSS_GRACE_S + CHECK_INTERVAL_S:
                no_output_since = manager._charge_keep_no_output_since = now
            manager._charge_keep_no_output_seen_at = now
            report['manual_no_output_s'] = round(now - no_output_since, 1)
            reset_due = (now - no_output_since >= NO_OUTPUT_RESET_GRACE_S
                and _manual_start_without_output(physical, initial, charging)
                and now >= getattr(manager, '_charge_keep_no_output_reset_at', 0.))
        else:
            manager._charge_keep_no_output_since = None
        # AMR charging=true can remain set when the charger supplies 0 A.
        # Verify both signals before treating the charge as sustained.
        if charging is True and output:
            manager._charge_keep_loss_since=None
            manager._charge_keep_unconfirmed_starts = 0
            manager._charge_keep_reset_count = 0
            manager._charge_keep_no_output_reset_at = 0.
            report.update(state='CHARGING',message='DO2 ON · 현재 AMR charging=true 확인')
            if not force_start:return
        else:
            since=getattr(manager,'_charge_keep_loss_since',None)
            if since is None:since=now;manager._charge_keep_loss_since=since
            report.update(state='WAIT_AMR_FEEDBACK' if charging is None else 'CHARGE_LOST',
                loss_elapsed_s=max(0.,now-since),
                message=('AMR 최신 충전 신호 미확인 · 충전 재확인 중' if charging is None
                    else 'AMR charging=true이나 충전기 실출력 없음 · 충전 재시작 감시' if charging
                    else 'AMR 충전 중 아님 · 충전 재시작 감시'))
            if charging is None and not force_start:
                return
            immediate=off or (not output and stopped)
            if not (force_start or cp_cycle_restart or immediate or reset_due) and now-since<LOSS_GRACE_S:return
        if (not (force_start or reset_due or off) and _manual_start_without_output(physical, initial, charging)
                and getattr(manager, '_charge_keep_no_output_reset_at', 0.) > now):
            report.update(state='WAIT_RETRY', recovery_stage='NO_OUTPUT_BACKOFF',
                message='무출력 복구 재시도 간격 대기 · 현재 DO2/AMR/충전기 감시 유지')
            return
        if not (force_start or reset_due) and now<getattr(manager,'_charge_keep_retry_at',0.):return
        rearming = True
        guard()
        manager._charge_keep_retry_at=now+RETRY_INTERVAL_S
        if reset_due:
            # STOP is a rearm step for confirmed currentless manual sessions.
            # Keep DO2 and DO5 intact and verify the same interlocks before START.
            actual = await _query_output(manager)
            guard()
            if actual is not True:
                raise ChargeKeepPaused('무출력 복구 직전 DO2 ON 실출력 미확인')
            physical, initial = await read_status()
            if not _manual_start_without_output(physical, initial, await read_charging(c)):
                manager._charge_keep_no_output_since = None
                raise ChargeKeepPaused('무출력 복구 직전 AMR/충전기 상태 변경 · 다음 감시에서 재확인')
            guard()
            reset_count = getattr(manager, '_charge_keep_reset_count', 0) + 1
            manager._charge_keep_reset_count = reset_count
            manager._charge_keep_no_output_reset_at = now + min(MAX_RESET_INTERVAL_S, NO_OUTPUT_RESET_INTERVAL_S * reset_count)
            report['recovery_attempt'] = reset_count
            from .charge_watch_log import record
            report['recovery'] = 'MANUAL_NO_OUTPUT'
            record(c, 'LIVE_CHARGE', dict(report, state='RECOVERING_NO_OUTPUT',
                message='DO2 ON · AMR 충전 OFF · START 수락 후 무출력 지속 · 충전기 STOP 후 실정지 확인'))
            result = await wire(send_charger_control, 'stop_charge')
            if not result.get('acknowledged'):
                raise RuntimeError('무출력 복구 STOP API 미수락 · 새 START 보류')
            for check in range(2):
                if check:
                    await asyncio.sleep(.2)
                physical, initial = await read_status()
                if not _charger_is_stopped(physical, initial) or physical.get('is_manual') is not True:
                    raise ChargeKeepPaused('무출력 복구 STOP 후 실정지/수동 모드 미확인 · 새 START 보류')
            if await _query_output(manager) is not True:
                raise ChargeKeepPaused('무출력 복구 START 직전 DO2 ON 실출력 미확인')
            if await read_charging(c) is not False:
                raise ChargeKeepPaused('무출력 복구 START 직전 AMR 충전 OFF 실상태 미확인')
            guard()
            manager._charge_keep_no_output_since = None
        elif physical.get('is_manual') is not True:
            # Keep STOP/readback/MANUAL ordering for mode changes.
            from .mode3_charger import _prepare_manual_bounded
            await _prepare_manual_bounded(c,guard=guard)
        if manual_emergency is not None:
            await verify_emergency_inputs(c,manual_emergency)
            if await _query_output(manager) is not True:
                raise ChargeKeepPaused('수동 START 직전 DO2 ON 실출력 미확인')
            guard()
        if stationary_emc is not None:
            await wait_robot_stopped(c,guard=guard)
            await verify_emergency_inputs(c,stationary_emc);guard()
            actual=await _query_output(manager);guard()
            report['do2']=actual
            if actual is not True:
                state='OFF' if actual is False else '미확인'
                raise ChargeKeepPaused(f'EMC ON · START 직전 실제 DO2 {state} · START 미전송')
        start_issued=True
        count = getattr(manager, '_charge_keep_unconfirmed_starts', 0) + 1
        manager._charge_keep_unconfirmed_starts = count
        manager._charge_keep_retry_at = time.monotonic() + min(60., RETRY_INTERVAL_S * 2 ** min(3,count-1))
        report['start_attempt'] = count
        result=await wire(send_charger_control,'start_charge')
        if not result.get('acknowledged'):raise RuntimeError('CHARGE_KEEP_START_REJECTED: START API 미수락')
        manager._charge_keep_restarts=getattr(manager,'_charge_keep_restarts',0)+1
        report.update(state='START_REQUESTED',restart_count=manager._charge_keep_restarts,
            last_start_at=time.time(),message=('무출력 복구 STOP 실정지 확인 후 ' if reset_due else '')
            +'DO2 ON · 수동 충전 START 수락 · 실제 AMR 충전 재확인 대기')
        try:
            charging=await read_charging(c);guard();report['amr_charging']=charging
            physical, _ = await read_status()
            report['charger']=physical
            if charging is True and has_output(physical):
                manager._charge_keep_loss_since=None
                manager._charge_keep_unconfirmed_starts = 0
                manager._charge_keep_reset_count = 0
                manager._charge_keep_no_output_reset_at = 0.
                report.update(state='CHARGING',message='START 후 현재 AMR charging=true 확인')
        except ChargeKeepPaused:raise
        except ChargerStatusUnverified:raise
        except Exception as exc:
            if str(exc).startswith('CHARGE_KEEP_ABORTED'):raise
            report['amr_read_error']=str(exc) or type(exc).__name__
    except ChargerStatusUnverified as exc:
        manager._charge_keep_no_output_since = None
        failure_time = time.monotonic()
        since = getattr(manager, '_charge_keep_charger_failed_since', None)
        if since is None:
            since = manager._charge_keep_charger_failed_since = failure_time
        failures = getattr(manager, '_charge_keep_charger_failures', 0) + 1
        manager._charge_keep_charger_failures = failures
        delay = min(STATUS_RETRY_MAX_S, max(STATUS_RETRY_MIN_S,
            2 * getattr(manager, '_charge_keep_charger_retry_delay', 0.)))
        manager._charge_keep_charger_retry_delay = delay
        manager._charge_keep_charger_read_at = failure_time + delay
        downtime = round(failure_time - since, 1)
        report.update(state='WAIT_CHARGER_STATUS', charger=None, retry_in_s=delay,
            recovery_stage='LONG_COMM_FAULT' if downtime >= LONG_COMM_FAULT_S else 'RECONNECTING',
            connection_failures=failures, elapsed_s=downtime,
            message=f'충전기 19106 상태 재연결 중 · 연속 {failures}회 실패, {downtime:g}초 경과 · {exc} · {delay:g}초 후 재조회')
    except ChargeKeepPaused as exc:
        manager._charge_keep_no_output_since = None
        report.update(state='PAUSED',message=str(exc));return False
    except (Exception,asyncio.CancelledError) as exc:
        manager._charge_keep_no_output_since = None
        report.update(state='WAIT_RETRY',message=str(exc) or type(exc).__name__)
        if start_issued and (isinstance(exc,asyncio.CancelledError) or str(exc).startswith('CHARGE_KEEP_ABORTED')):
            from .mode3_charger import stop_manual_contact_charger
            try:await stop_manual_contact_charger(c,lock_held=True,timeout_s=2.)
            except Exception as cleanup:report['message']+=' · STOP: '+str(cleanup)
        if isinstance(exc,asyncio.CancelledError):raise
        if str(exc).startswith('CHARGE_KEEP_ABORTED'):return False
    finally:
        manager._charge_keep_status=report.get('message','현재 충전 실상태 확인 중')
        report['updated_at']=time.time()
        _SEER_CHARGER_TX_LOCK.release()
        from .charge_watch_log import observation
        observation(manager,report)
