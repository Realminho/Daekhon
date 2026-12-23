"""One bounded velocity stream from DO2 ON to the camera ΔZ endpoint."""
from __future__ import annotations

import asyncio
import math
import time
from collections.abc import Mapping

from . import marker_charge_observer as camera
from .drive_limits import ManualDriveLimits


LEASE_MS = 450
REFRESH_S = 0.10
CONTROL_ACK_BUDGET_S = 0.35
STATE_READ_BUDGET_S = 0.65
IMU_MAX_AGE_S = 1.5
DO2_MAX_AGE_S = 1.0
FEEDBACK_RECOVERY_S = 3.0
SUPERVISOR_INTERVAL_S = 0.02


def _abort_control(vehicle):
    if getattr(vehicle, '_ports', None):
        from .docking_action import _abort_docking_control_transport
        return _abort_docking_control_transport(vehicle)
    return False


def _accepted(response):
    return isinstance(response, Mapping) and response.get('ret_code', 0) in (0, None)


def _contact_guard(vehicle, remaining):
    if (bool(getattr(vehicle, '_motor_fault_present', False))
            or bool(getattr(getattr(vehicle, 'motor_recovery', None), 'active', False))):
        raise RuntimeError('MOTOR_RECOVERY_STOP: 52135 감지로 현재 접촉 전진 종료 · 새 요청 필요')
    if (bool(getattr(vehicle, '_emergency', False))
            or bool(getattr(vehicle, '_blocked', False))
            or bool(getattr(vehicle, '_mode3_output_stop_requested', False))):
        raise RuntimeError('CONTACT_PUSH_SAFETY_STOP: 연속 전진 중 비상정지/BLOCKED/명시적 정지')
    manager = getattr(vehicle, 'auto_charge', None)
    if (not bool(getattr(vehicle, '_dock_charge_in_progress', False))
            or not bool(getattr(vehicle, '_dock_charge_camera_aligned', False))
            or bool(getattr(manager, '_external_departure_override', False))):
        raise RuntimeError('CONTACT_PUSH_SAFETY_STOP: 연속 전진 중 PASS/도킹/출발 상태 변경')
    if remaining() <= 0:
        raise RuntimeError('CONTACT_PUSH_TIMEOUT: DO2 보정 중 전체 전진 제한 도달')


async def ensure_mode3_do2_on(vehicle, check_do2, remaining, diagnostics, publish):
    """Demand real ON readback; reassert DO2 for at most three seconds.

    This never turns DO2 OFF or changes charger mode. Initial callers remain
    stationary. An established continuous owner may keep its positive stream
    during this bounded recovery, subject to independent IMU/camera guards.
    """
    try:
        return await _ensure_mode3_do2_on(vehicle, check_do2, remaining, diagnostics, publish)
    except asyncio.CancelledError:
        diagnostics['do2_recovery_status'] = 'CANCELLED'
        raise
    except Exception:
        diagnostics['do2_recovery_status'] = 'FAILED'
        raise
    finally:
        diagnostics['do2_recovery_active'] = False


async def _ensure_mode3_do2_on(vehicle, check_do2, remaining, diagnostics, publish):
    _contact_guard(vehicle, remaining)
    started = time.monotonic()
    deadline = started + min(FEEDBACK_RECOVERY_S, max(0., remaining()))
    diagnostics['do2_check_started_at_mono'] = started
    diagnostics['do2_recovery_deadline_mono'] = deadline
    diagnostics['do2_recovery_active'] = False
    diagnostics['do2_recovery_status'] = 'CHECKING'
    last_problem = 'DO2 ON 실상태 대기'
    last_publish = 0.
    while True:
        _contact_guard(vehicle, remaining)
        budget = min(STATE_READ_BUDGET_S, deadline - time.monotonic(), remaining())
        if budget <= 0:
            diagnostics.update(do2_recovery_active=False, do2_recovery_status='FAILED')
            raise RuntimeError(f'CONTACT_PUSH_DO2_RECOVERY_FAILED: 3초 이내 DO2 ON 실상태 미확인 · {last_problem}')
        try:
            on = await asyncio.wait_for(check_do2(), timeout=max(.001, budget))
            _contact_guard(vehicle, remaining)
            if on is True:
                was_recovering = bool(diagnostics['do2_recovery_active'])
                diagnostics.update(do2_recovery_active=False, do2_recovery_status='ON_CONFIRMED',
                                   do2_last_confirmed_at_mono=time.monotonic())
                if was_recovering:
                    diagnostics['do2_recovery_count'] = int(diagnostics.get('do2_recovery_count', 0)) + 1
                    publish('running', 'CONTACT_DO2_RECOVERED', 'DO2 재ON · 현재 ON 실출력 확인 · 연속 전진 유지')
                return True
            last_problem = 'API1013 DO2 OFF'
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            _contact_guard(vehicle, remaining)
            last_problem = f'{type(exc).__name__}: {exc}'
        if not diagnostics['do2_recovery_active']:
            diagnostics['do2_recovery_started_at_mono'] = time.monotonic()
        diagnostics.update(do2_recovery_active=True, do2_recovery_status='REASSERTING_ON',
                           do2_recovery_last_problem=last_problem)
        now = time.monotonic()
        if now - last_publish >= .20:
            publish('running', 'CONTACT_DO2_RECOVERY',
                    f'DO2 ON 재확인/재ON 중 · 남은 {max(0., deadline-now):.2f}초 · {last_problem}')
            last_publish = now
        _contact_guard(vehicle, remaining)
        budget = min(STATE_READ_BUDGET_S, deadline - time.monotonic(), remaining())
        if budget > 0:
            try:
                setter = getattr(getattr(vehicle, 'io', None), 'set_do', None)
                if not callable(setter):
                    raise RuntimeError('DO2 출력 제어 없음')
                response = await asyncio.wait_for(setter(2, True), timeout=max(.001, budget))
                _contact_guard(vehicle, remaining)
                if isinstance(response, Mapping) and response.get('ret_code', 0) not in (0, None):
                    raise RuntimeError(f'DO2 ON 요청 거부: {response!r}')
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                _contact_guard(vehicle, remaining)
                diagnostics['do2_recovery_last_problem'] = f'{type(exc).__name__}: {exc}'
        delay = min(.10, max(0., deadline - time.monotonic()), max(0., remaining()))
        if delay > 0:
            await asyncio.sleep(delay)


async def run_continuous_contact(vehicle, *, action_id, baseline_seq, target_dz_mm,
                                 speed_mps, reference_yaw_rad, remaining, check_do2,
                                 diagnostics, publish, timeout_error, check_charger=None,
                                 align_to_marker=False):
    """Renew finite API2010 velocity until ΔZ, independently of charging state.

    Independent sensor workers prevent DO2 recovery from delaying IMU refresh.
    Established ON may recover for three seconds without interrupting healthy
    motion; stale IMU pauses and must recover within three seconds of its last
    valid sample. An uncertain positive motion ACK is never replayed.
    """
    speed, target, heading = map(float, (speed_mps, target_dz_mm, reference_yaw_rad))
    if not all(math.isfinite(v) for v in (speed, target, heading)):
        raise ValueError('continuous contact speed/target/heading must be finite')
    if not .001 <= speed <= .02 or not -100. <= target <= 0.:
        raise ValueError('continuous contact requires speed 0.001..0.02m/s and target -100..0mm')
    limits = ManualDriveLimits.from_env().validated()
    pin_alignment = None
    if align_to_marker:
        from .pin_insertion import (MAX_SPEED_MPS, PinInsertionAlignment,
                                    PinAlignmentError, endpoint_aligned, validated_errors)
        pin_alignment = PinInsertionAlignment()
        speed = min(speed, MAX_SPEED_MPS)
        diagnostics.update(pin_alignment_enabled=True, pin_alignment_version='PIN_INSERT_V24',
                           pin_insert_speed_mps=speed, pin_turn_cap_deg_s=.20)
    limits.validate_command(vx_mps=speed, vy_mps=0., angular_deg_s=0.)
    shared = dict(desired=None, yaw=None, imu_at=None, do2=None, do2_at=None,
                  failure=None, motion_task=None, stopping=False, stopped=True,
                  stop_at=None, shutdown=False)
    wake = asyncio.Event()
    phase = bool(diagnostics.get('charging_contact_seen', False))
    producer = identity = None
    camera_wait_since = None
    camera_seen = False
    confirmation_key = None
    confirmations = 0
    nominal_total_mm = nominal_post_mm = 0.
    last_account = time.monotonic()
    initial_wait = time.monotonic()
    primary_error = None
    last_publish_at = 0.
    last_publish_stage = None
    diagnostics.update(contact_drive_mode='CONTINUOUS_API2010', motion_refresh_count=0,
        charging_latch_stop_count=0, charging_transition_kept_stream=False,
        motion_lease_ms=LEASE_MS, motion_refresh_interval_s=REFRESH_S,
        commanded_distance_is_measured=False, post_charge_completion_basis='CAMERA_DZ',
        post_charge_target_dz_mm=target, post_charge_push_measured_mm=None,
        post_charge_push_measurement_source='CURRENT_CAMERA_PNP_DZ')

    def emit(stage, message):
        nonlocal last_publish_at, last_publish_stage
        now = time.monotonic()
        # Recorder/report callbacks are synchronous. Keep them out of the
        # 50Hz control/safety cadence except for an immediate stage change.
        if stage != last_publish_stage or now - last_publish_at >= .20:
            publish('running', stage, message)
            last_publish_at, last_publish_stage = now, stage

    def hard_guard():
        if remaining() <= 0:
            raise timeout_error()
        _contact_guard(vehicle, remaining)

    def feedback_ready():
        now = time.monotonic()
        if shared['imu_at'] is None or shared['do2_at'] is None:
            return False
        if now - shared['imu_at'] > IMU_MAX_AGE_S:
            return False  # Supervisor pauses while the IMU-only worker retries.
        if now - shared['do2_at'] > DO2_MAX_AGE_S:
            recovering = bool(diagnostics.get('do2_recovery_active'))
            deadline = float(diagnostics.get('do2_recovery_deadline_mono', 0.) or 0.)
            if not recovering or now >= deadline:
                return False
        if shared['do2'] is not True:
            return False
        return True

    def current_camera():
        raw = getattr(vehicle, '_mode3_dz_sample', None)
        if isinstance(raw, Mapping):
            if producer is not None and raw.get('producer_id') != producer:
                raise RuntimeError('CONTACT_PUSH_CAMERA_DZ_SESSION_CHANGED: 연속 전진 중 카메라 세션 변경')
            if identity is not None and raw.get('target_identity') != identity:
                raise RuntimeError('CONTACT_PUSH_CAMERA_DZ_TARGET_CHANGED: 연속 전진 중 마커 정답 변경')
        return camera.read_mode3_dz_sample(vehicle, action_id=action_id,
                                         max_age_s=.20 if pin_alignment is not None else .5)

    def positive_guard():
        hard_guard()
        if shared['shutdown'] or shared['stopping'] or shared['desired'] is None:
            return False
        if not feedback_ready():
            return False
        try:
            sample = current_camera()
        except camera.Mode3DzSampleError:
            return False
        if float(sample['dz_mm']) <= target:
            return False
        if pin_alignment is not None:
            try:
                validated_errors(sample)
            except PinAlignmentError:
                return False
            # Camera and supervisor may wake in opposite order. A newly
            # published valid frame must not starve an otherwise current
            # command; freshness and corridor bounds remain mandatory.
            if time.monotonic() - diagnostics.get('pin_command_at_mono', 0.) > .15:
                return False
        return True

    async def imu_worker():
        try:
            while not shared['shutdown']:
                hard_guard()
                try:
                    yaw = float(await asyncio.wait_for(vehicle.read_imu_heading_rad(),
                        timeout=min(STATE_READ_BUDGET_S, max(.001, remaining()))))
                except asyncio.CancelledError:
                    raise
                except Exception as exc:
                    hard_guard()
                    diagnostics.update(imu_recovery_status='RETRYING', imu_last_read_error=f'{type(exc).__name__}: {exc}')
                    await asyncio.sleep(.08)
                    continue
                hard_guard()
                error = (yaw - heading + math.pi) % (2. * math.pi) - math.pi
                if not math.isfinite(yaw) or abs(error) > math.radians(2.):
                    raise RuntimeError('CONTACT_PUSH_IMU_DEVIATION: 연속 전진 IMU 유효성/2도 헤딩 범위 이탈')
                shared.update(yaw=yaw, imu_at=time.monotonic())
                diagnostics.update(contact_imu_heading_error_deg=math.degrees(error),
                                   imu_recovery_status='CURRENT', imu_last_valid_at_mono=shared['imu_at'])
                wake.set()
                await asyncio.sleep(.10)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            shared['failure'] = exc
            shared['desired'] = None
            wake.set()

    async def do2_worker():
        try:
            while not shared['shutdown']:
                hard_guard()
                await ensure_mode3_do2_on(vehicle, check_do2, remaining, diagnostics, publish)
                hard_guard()
                shared.update(do2=True, do2_at=time.monotonic())
                wake.set()
                await asyncio.sleep(.15)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            shared['failure'] = exc
            shared['desired'] = None
            wake.set()

    async def charger_worker():
        try:
            while not shared['shutdown']:
                hard_guard()
                diagnostics['contact_charger_keeper_status'] = 'CHECKING'
                result = await asyncio.wait_for(check_charger(), timeout=max(.001, min(3.2, remaining())))
                hard_guard()
                if result is False or isinstance(result, Mapping) and result.get('start_verified') is False:
                    raise RuntimeError('CONTACT_PUSH_CHARGER_START_UNCONFIRMED: 3초 보정 후 START 실상태 미확인')
                diagnostics.update(contact_charger_keeper_status='START_CONFIRMED',
                                   contact_charger_keeper_at_mono=time.monotonic())
                await asyncio.sleep(.5)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            diagnostics['contact_charger_keeper_status'] = 'FAILED'
            shared['failure'] = RuntimeError(f'CONTACT_PUSH_CHARGER_START_UNCONFIRMED: {exc}')
            shared['desired'] = None
            wake.set()

    async def stop_drive(*, force=False):
        shared['desired'] = None
        shared['stopping'] = True
        wake.set()
        pending = shared['motion_task']
        if pending is not None and not pending.done():
            _abort_control(vehicle)  # Detach the old transport BEFORE cancellation.
            pending.cancel()
            try:
                await asyncio.wait_for(asyncio.shield(pending), timeout=.30)
            except (asyncio.CancelledError, Exception):
                pass
            if not pending.done():
                raise RuntimeError('CONTACT_PUSH_STOP_FAILED: 진행 중 전진 요청 정리 미확인')
        if force or not shared['stopped']:
            try:
                sender = getattr(vehicle, 'send_command', None)
                if not callable(sender):
                    from .docking_action import _safe_stop
                    result = await _safe_stop(vehicle, timeout_s=.65)
                    if 'confirmed' not in result or 'transport failed' in result:
                        raise RuntimeError(result)
                else:
                    result = await asyncio.wait_for(sender('stop', timeout=.65), timeout=.80)
                    if not _accepted(result):
                        raise RuntimeError(f'API2000 rejected: {result!r}')
            except Exception as exc:
                raise RuntimeError(f'CONTACT_PUSH_STOP_FAILED: {type(exc).__name__}: {exc}') from exc
            shared['stop_at'] = time.monotonic()
            diagnostics['last_continuous_stop_at_mono'] = shared['stop_at']
        shared['stopped'] = True
        shared['stopping'] = False

    async def control_publisher():
        due = 0.
        try:
            while not shared['shutdown']:
                wake.clear()
                if not positive_guard():
                    try:
                        await asyncio.wait_for(wake.wait(), timeout=SUPERVISOR_INTERVAL_S)
                    except TimeoutError:
                        pass
                    continue
                delay = due - time.monotonic()
                if delay > 0:
                    await asyncio.sleep(min(delay, SUPERVISOR_INTERVAL_S))
                    continue
                desired = shared['desired']

                async def deliver():
                    # Guard again when this Task actually gets its event-loop
                    # turn, before it can queue a request behind the port lock.
                    if not positive_guard():
                        return {'skipped_before_delivery': True}
                    shared['stopped'] = False
                    return await vehicle.control.drive_native(vx_mps=desired[0], vy_mps=0.,
                        w_rad_s=desired[1], duration_ms=LEASE_MS, timeout=CONTROL_ACK_BUDGET_S)

                sent_at = time.monotonic()
                pending = asyncio.create_task(deliver())
                shared['motion_task'] = pending
                try:
                    response = await asyncio.wait_for(asyncio.shield(pending),
                                                     timeout=CONTROL_ACK_BUDGET_S)
                except asyncio.CancelledError:
                    if shared['stopping'] or shared['shutdown']:
                        continue
                    raise
                if not _accepted(response):
                    raise RuntimeError(f'API2010 rejected: {response!r}')
                if not response.get('skipped_before_delivery', False):
                    diagnostics['motion_refresh_count'] += 1
                    diagnostics['last_motion_ack_at_mono'] = time.monotonic()
                shared['motion_task'] = None
                due = sent_at + REFRESH_S
        except asyncio.CancelledError:
            raise
        except TimeoutError:
            shared['failure'] = RuntimeError('CONTACT_PUSH_MOTION_UNCONFIRMED: API2010 응답 제한 · 재전송 금지')
            shared['desired'] = None
        except Exception as exc:
            shared['failure'] = RuntimeError(f'CONTACT_PUSH_MOTION_UNCONFIRMED: {type(exc).__name__}: {exc} · 재전송 금지')
            shared['desired'] = None

    imu_task = asyncio.create_task(imu_worker(), name='mode3-contact-imu')
    do2_task = asyncio.create_task(do2_worker(), name='mode3-contact-do2')
    control_task = asyncio.create_task(control_publisher(), name='mode3-contact-control')
    charger_task = (asyncio.create_task(charger_worker(), name='mode3-contact-charger')
                    if check_charger is not None else None)
    worker_tasks = [imu_task, do2_task, control_task] + ([charger_task] if charger_task is not None else [])
    try:
        while True:
            hard_guard()
            if shared['failure'] is not None:
                raise shared['failure']
            if any(task.done() for task in worker_tasks):
                raise RuntimeError('CONTACT_PUSH_WORKER_STOPPED: 센서/연속 제어 작업 종료 · 정지')
            now = time.monotonic()
            elapsed = max(0., now - last_account)
            last_account = now
            if not shared['stopped'] and shared['desired'] is not None:
                increment = float(shared['desired'][0]) * elapsed * 1000.
                nominal_total_mm += increment
                if phase:
                    nominal_post_mm += increment
            diagnostics['commanded_mm'] = nominal_total_mm
            diagnostics['post_charge_push_commanded_mm'] = nominal_total_mm
            diagnostics['post_charge_nominal_after_signal_mm'] = nominal_post_mm
            diagnostics['contact_commanded_mm_estimated'] = nominal_total_mm
            previously_phase = phase
            seq = getattr(vehicle, '_charging_status_seq', None)
            fresh_true = (bool(getattr(vehicle, '_charging', False))
                          and (seq is None or int(seq) > int(baseline_seq)))
            if fresh_true or int(getattr(vehicle, '_charging_last_true_seq', 0) or 0) > int(baseline_seq):
                phase = True
                diagnostics['charging_contact_seen'] = True
            if not feedback_ready():
                if pin_alignment is not None:
                    pin_alignment.pause()
                shared['desired'] = None
                confirmations = 0
                confirmation_key = None
                diagnostics['post_charge_dz_confirmation_count'] = 0
                await stop_drive()
                imu_age = None if shared['imu_at'] is None else now - shared['imu_at']
                diagnostics['imu_feedback_age_s'] = imu_age
                if imu_age is not None and imu_age > IMU_MAX_AGE_S:
                    diagnostics['imu_recovery_status'] = 'PAUSED_WAITING_FRESH'
                    emit('CONTACT_IMU_RECOVERY',
                         f'전진 정지 · IMU 현재 응답 재확인 중 · 마지막 유효 응답 {imu_age:.2f}/3초')
                    if imu_age >= FEEDBACK_RECOVERY_S:
                        raise RuntimeError('CONTACT_PUSH_IMU_RECOVERY_FAILED: 마지막 유효 IMU 이후3초 갱신 미확인')
                elif shared['imu_at'] is None and now - initial_wait >= FEEDBACK_RECOVERY_S:
                    raise RuntimeError('CONTACT_PUSH_IMU_RECOVERY_FAILED: 최초3초 이내 IMU 응답 미확인')
                elif shared['do2_at'] is None:
                    emit('CONTACT_DO2_RECOVERY', '최초 DO2 ON 실상태 확인 중 · 전진 대기')
                else:
                    emit('CONTACT_DO2_RECOVERY', 'DO2 ON 현재 실출력 재확인 중 · 전진 대기')
                await asyncio.sleep(SUPERVISOR_INTERVAL_S)
                continue
            diagnostics['imu_feedback_age_s'] = now - shared['imu_at']
            sample = None
            try:
                sample = current_camera()
            except camera.Mode3DzSampleError as exc:
                if pin_alignment is not None:
                    pin_alignment.pause()
                shared['desired'] = None
                confirmations = 0
                confirmation_key = None
                diagnostics['post_charge_dz_confirmation_count'] = 0
                if camera_wait_since is None:
                    camera_wait_since = now
                await stop_drive()
                emit('CONTACT_CAMERA_DZ_WAIT', f'DO2 ON · 정지 상태에서 현재 ΔZ 대기 · {exc}')
                if time.monotonic() - camera_wait_since > (2. if camera_seen else 5.):
                    raise RuntimeError(f'CONTACT_PUSH_CAMERA_DZ_FEEDBACK_UNAVAILABLE: {exc}') from exc
                await asyncio.sleep(SUPERVISOR_INTERVAL_S)
                continue
            if producer is None:
                producer, identity = sample['producer_id'], sample['target_identity']
            camera_seen = True
            camera_wait_since = None
            dz = float(sample['dz_mm'])
            diagnostics.update(post_charge_current_dz_mm=dz,
                post_charge_camera_frame_seq=sample['seq'], post_charge_camera_producer_id=producer)
            if phase and not previously_phase and not shared['stopped'] and dz > target:
                diagnostics['charging_transition_kept_stream'] = True
            if dz <= target:
                await stop_drive(force=shared['stop_at'] is None)
                if pin_alignment is not None and not endpoint_aligned(sample):
                    raise PinAlignmentError('PIN_INSERT_ENDPOINT_MISALIGNED: 목표 ΔZ 도달 후 ΔX/각도 허용오차 미충족 · 추가 전진 금지')
                key = (sample['producer_id'], int(sample['seq']))
                if float(sample['updated_at_mono']) >= float(shared['stop_at']) and key != confirmation_key:
                    confirmations += 1
                    confirmation_key = key
                diagnostics['post_charge_dz_confirmation_count'] = confirmations
                emit('CONTACT_CAMERA_DZ_CONFIRM',
                    f'목표 ΔZ {target:g}mm 도달 · 현재 {dz:.3f}mm · 정지 프레임 확인 {confirmations}/2')
                if confirmations >= 2:
                    hard_guard()
                    feedback_ready()
                    latest = current_camera()
                    if pin_alignment is not None and not endpoint_aligned(latest):
                        raise PinAlignmentError('PIN_INSERT_ENDPOINT_MISALIGNED: 현재 ΔX/각도 허용오차 미충족 · 정지 유지')
                    diagnostics['post_stop_do2_confirmed'] = bool(
                        shared['do2_at'] >= shared['stop_at']
                        and time.monotonic() - shared['do2_at'] <= DO2_MAX_AGE_S
                        and not diagnostics.get('do2_recovery_active', False)
                        and diagnostics.get('do2_recovery_status') == 'ON_CONFIRMED')
                    charger_ready = (check_charger is None or (
                        diagnostics.get('contact_charger_keeper_status') == 'START_CONFIRMED'
                        and time.monotonic() - float(diagnostics.get('contact_charger_keeper_at_mono', 0.)) <= 1.0))
                    diagnostics['post_stop_charger_start_confirmed'] = charger_ready
                    if (float(latest['dz_mm']) <= target
                            and diagnostics['post_stop_do2_confirmed'] and charger_ready):
                        return {'dz_mm': float(latest['dz_mm']), 'commanded_mm': nominal_total_mm}
                    if not charger_ready:
                        emit('CONTACT_CHARGER_START_RECOVERY',
                             '목표 ΔZ 도달 · 모터 정지 유지 · 진행 중인 충전기 START 보정/실상태 확인 대기')
                await asyncio.sleep(SUPERVISOR_INTERVAL_S)
                continue
            confirmations = 0
            confirmation_key = None
            diagnostics['post_charge_dz_confirmation_count'] = 0
            yaw_error = (float(shared['yaw']) - heading + math.pi) % (2. * math.pi) - math.pi
            angular = 0. if abs(yaw_error) <= math.radians(.05) else max(
                -math.radians(.5), min(math.radians(.5), -1.2 * yaw_error))
            if pin_alignment is not None:
                angular = pin_alignment.update(sample, now)
                diagnostics.update(pin_dx_mm=sample.get('dx_mm'), pin_dyaw_deg=sample.get('dyaw_deg'),
                    pin_filtered_dx_mm=pin_alignment.dx, pin_filtered_dyaw_deg=pin_alignment.yaw,
                    pin_alignment_frame_seq=sample['seq'])
                if angular is None:
                    await stop_drive()
                    emit('PIN_INSERT_ACQUIRING', '4번 · 현재 ΔX/각도 3프레임 확인 · DO2 ON · 정지 대기')
                    await asyncio.sleep(SUPERVISOR_INTERVAL_S)
                    continue
                # Camera owns the small turn correction in mode 4. IMU still
                # enforces its existing fresh-feedback and ±2-degree guards;
                # summing old IMU centering here would fight camera alignment.
                diagnostics['pin_turn_command_deg_s'] = math.degrees(angular)
                diagnostics['pin_command_at_mono'] = now
            desired_speed = speed
            limits.validate_command(vx_mps=desired_speed, vy_mps=0., angular_deg_s=math.degrees(angular))
            shared['desired'] = (desired_speed, angular)
            wake.set()
            diagnostics['operation'] = 'CONTINUOUS_API1014+2010'
            emit('CONTACT_CAMERA_DZ_PUSH',
                f'DO2 ON · 연속 전진 {desired_speed * 1000.:g}mm/s · '
                f'현재 ΔZ {float(sample["dz_mm"]):.3f}mm → 목표 {target:g}mm · charging={bool(getattr(vehicle, "_charging", False))}'
                + (f' · 4번 ΔX {sample["dx_mm"]:.3f}mm / Δ각도 {sample["dyaw_deg"]:.3f}° / 조향 {math.degrees(angular):.3f}°/s'
                   if pin_alignment is not None else ''))
            await asyncio.sleep(SUPERVISOR_INTERVAL_S)
    except BaseException as exc:
        primary_error = exc
        raise
    finally:
        shared['desired'] = None
        shared['shutdown'] = True
        wake.set()
        try:
            await stop_drive(force=primary_error is not None or shared['stop_at'] is None or not shared['stopped'])
        except Exception as exc:
            diagnostics['continuous_stop_error'] = str(exc)
            if primary_error is not None:
                add_note = getattr(primary_error, 'add_note', None)
                if callable(add_note):
                    add_note(str(exc))
            else:
                raise
        finally:
            for task in worker_tasks:
                task.cancel()
            for task in worker_tasks:
                try:
                    # A charger callback may be draining one already-issued
                    # threaded START before root cleanup sends charger STOP.
                    await asyncio.wait_for(asyncio.shield(task), timeout=3.2 if task is charger_task else .8)
                except (asyncio.CancelledError, Exception):
                    pass
