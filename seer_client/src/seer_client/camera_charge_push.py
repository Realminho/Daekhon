"""Mode-3 post-charging motion ends at a fresh optical ΔZ endpoint."""
from __future__ import annotations

import asyncio
import math
import time

from . import marker_charge_observer as camera


async def push_to_camera_dz(vehicle, *, action_id, target_dz_mm, speed_mps,
                            reference_yaw_rad, remaining, check_do2, diagnostics,
                            publish, timeout_error):
    """Keep DO2/charger state; the caller owns final AMR stop and failure cleanup.

    Each positive command is the existing IMU/API2010 primitive, at most100ms.
    A fresh camera frame after its zero command determines the next movement.
    Neither SEER localized XY nor a requested-distance sum is a stop target.
    """
    target = float(target_dz_mm)
    speed = float(speed_mps)
    if not math.isfinite(target) or not -100. <= target <= 0.:
        raise ValueError('post_charge_target_dz_mm must be -100..0 mm')
    if not math.isfinite(speed) or not .001 <= speed <= .02:
        raise ValueError('post_charge_push_speed_mps must be 0.001..0.02 m/s')
    diagnostics.update(post_charge_completion_basis='CAMERA_DZ',
                       post_charge_target_dz_mm=target,
                       post_charge_push_measurement_source='CURRENT_CAMERA_PNP_DZ',
                       post_charge_push_measured_mm=None,
                       post_charge_current_dz_mm=None,
                       post_charge_dz_confirmation_count=0)
    commanded = float(diagnostics.get('post_charge_push_commanded_mm', 0.) or 0.)
    previous_key = None
    target_identity = None
    phase_producer = None
    first_dz = None
    confirmations = 0

    def guard():
        if bool(getattr(vehicle, '_emergency', False)) or bool(getattr(vehicle, '_blocked', False)):
            raise RuntimeError('CONTACT_PUSH_SAFETY_STOP: ΔZ 전진 중 비상정지/BLOCKED')
        manager = getattr(vehicle, 'auto_charge', None)
        if (not bool(getattr(vehicle, '_dock_charge_in_progress', False))
                or not bool(getattr(vehicle, '_dock_charge_camera_aligned', False))
                or bool(getattr(manager, '_external_departure_override', False))):
            raise RuntimeError('CONTACT_PUSH_SAFETY_STOP: ΔZ 전진 중 PASS/도킹/출발 상태 변경')
        if remaining() <= 0:
            raise timeout_error()

    async def next_frame(*, not_before, startup=False):
        nonlocal previous_key, target_identity, phase_producer
        wait_until = time.monotonic() + (5. if startup else 2.)
        last_problem = '새 카메라 프레임 대기'
        while True:
            guard()
            task = getattr(vehicle, '_mode3_dz_observer_task', None)
            if task is not None and task.done():
                if task.cancelled():
                    raise RuntimeError('CONTACT_PUSH_CAMERA_DZ_OBSERVER_STOPPED: 카메라 관찰 취소')
                problem = task.exception()
                raise RuntimeError('CONTACT_PUSH_CAMERA_DZ_OBSERVER_STOPPED: ' + str(problem or '관찰 종료'))
            try:
                sample = camera.read_mode3_dz_sample(vehicle, action_id=action_id, max_age_s=.5)
                key = (sample['producer_id'], int(sample['seq']))
                stamp = float(sample['updated_at_mono'])
                if phase_producer is not None and sample['producer_id'] != phase_producer:
                    raise RuntimeError('CONTACT_PUSH_CAMERA_DZ_SESSION_CHANGED: 충전 중 카메라 세션 변경')
                if target_identity is not None and sample['target_identity'] != target_identity:
                    raise RuntimeError('CONTACT_PUSH_CAMERA_DZ_TARGET_CHANGED: 충전 중 마커 정답 변경')
                if (previous_key is None or key[1] > previous_key[1]) and stamp >= not_before:
                    previous_key = key
                    phase_producer = sample['producer_id']
                    target_identity = sample['target_identity']
                    return sample
                last_problem = '동일/전진 이전 프레임 · 새 ΔZ 대기'
            except camera.Mode3DzSampleError as exc:
                last_problem = str(exc)
            if time.monotonic() >= wait_until:
                raise RuntimeError('CONTACT_PUSH_CAMERA_DZ_FEEDBACK_UNAVAILABLE: ' + last_problem)
            publish('running', 'CONTACT_CAMERA_DZ_WAIT',
                    f'charging 감지 · 전진 정지 상태에서 현재 ΔZ 재검출 대기 · {last_problem}')
            await asyncio.sleep(min(.03, max(.001, remaining())))

    # The new passive producer replaces the LIVE producer. Discard its old
    # PASS frame and wait for a current observation before any post-charge move.
    not_before = time.monotonic()
    while True:
        guard()
        def before_motion():
            guard()
            latest = camera.read_mode3_dz_sample(vehicle, action_id=action_id, max_age_s=.5)
            if latest['producer_id'] != phase_producer or latest['target_identity'] != target_identity:
                raise RuntimeError('CONTACT_PUSH_CAMERA_DZ_SESSION_CHANGED: 모터 구동 전 세션/정답 변경')
            return float(latest['dz_mm']) > target

        if not await check_do2():
            raise RuntimeError('CONTACT_PUSH_DO2_OFF: ΔZ 전진/완료 확인 중 DO2 OFF')
        guard()
        sample = await next_frame(not_before=not_before, startup=first_dz is None)
        dz = float(sample['dz_mm'])
        if first_dz is None:
            first_dz = dz
        diagnostics.update(post_charge_current_dz_mm=dz,
                           post_charge_camera_progress_mm=first_dz - dz,
                           post_charge_camera_frame_seq=sample['seq'],
                           post_charge_camera_producer_id=sample['producer_id'])
        if dz <= target:
            confirmations += 1
            diagnostics['post_charge_dz_confirmation_count'] = confirmations
            publish('running', 'CONTACT_CAMERA_DZ_CONFIRM',
                    f'charging 감지 · 현재 ΔZ {dz:.3f}mm / 정지 목표 {target:g}mm · 정지 확인 {confirmations}/2')
            if confirmations >= 2:
                if not await check_do2():
                    raise RuntimeError('CONTACT_PUSH_DO2_OFF: 목표 ΔZ 도달 후 DO2 OFF')
                guard()
                try:
                    latest = camera.read_mode3_dz_sample(vehicle, action_id=action_id, max_age_s=.5)
                except camera.Mode3DzSampleError:
                    confirmations = 0
                    not_before = time.monotonic()
                    continue
                if latest['producer_id'] != phase_producer or latest['target_identity'] != target_identity:
                    raise RuntimeError('CONTACT_PUSH_CAMERA_DZ_SESSION_CHANGED: 목표 확인 중 세션/정답 변경')
                if float(latest['dz_mm']) <= target:
                    diagnostics['post_charge_current_dz_mm'] = float(latest['dz_mm'])
                    return {'dz_mm': float(latest['dz_mm']), 'commanded_mm': commanded}
                confirmations = 0
                not_before = float(sample['updated_at_mono'])
                continue
            # Confirm a different frame while stationary, with no extra pulse.
            not_before = float(sample['updated_at_mono'])
            continue
        confirmations = 0
        diagnostics['post_charge_dz_confirmation_count'] = 0
        guard()
        if not await check_do2():
            raise RuntimeError('CONTACT_PUSH_DO2_OFF: ΔZ 전진 직전 DO2 OFF')
        guard()
        # ΔZ decreases on approach. Reduce a final pulse near the optical goal.
        # A small positive floor avoids numerical zero steps; completion still
        # requires two actual frames at/beyond the target, not this request.
        step_mm = min(speed * 100., max(.05, (dz - target) * .5))
        diagnostics['operation'] = 'CAMERA_DZ_STEP/API1014+2010'
        publish('running', 'CONTACT_CAMERA_DZ_PUSH',
                f'charging 감지 · DO2 ON · 현재 ΔZ {dz:.3f}mm → 목표 {target:g}mm · '
                f'{speed * 1000.:g}mm/s IMU 전진 · 누적 명령 {commanded:.3f}mm')
        try:
            result = await asyncio.wait_for(vehicle.move_straight_imu_mm(
                step_mm, speed, reference_yaw_rad=reference_yaw_rad, allow_charging=True,
                before_motion=before_motion),
                timeout=max(.001, min(10., remaining())))
        except camera.Mode3DzSampleError as exc:
            # This hook runs after IMU acquisition and BEFORE positive drive.
            # A lost frame here is read-only waiting, never an ACK replay.
            diagnostics['camera_dz_wait_reason'] = str(exc)
            not_before = time.monotonic()
            continue
        except TimeoutError as exc:
            commanded += step_mm
            diagnostics['post_charge_push_commanded_mm'] = commanded
            diagnostics['last_timeout'] = str(exc) or type(exc).__name__
            if remaining() <= 0:
                raise timeout_error() from exc
            raise RuntimeError('CONTACT_PUSH_CAMERA_DZ_MOTION_UNCONFIRMED: 모터 명령 응답 불확실 · 정지 · 재전송 금지') from exc
        requested = float(result.get('distance_mm', step_mm)) if isinstance(result, dict) else step_mm
        if not math.isfinite(requested) or not 0. <= requested <= step_mm + 1e-6:
            raise RuntimeError('CONTACT_PUSH_DISTANCE_INVALID: ΔZ 전진 명령 응답 오류')
        commanded += requested
        diagnostics['post_charge_push_commanded_mm'] = commanded
        # Never steer from a frame captured before this pulse's explicit zero.
        not_before = time.monotonic()
