"""Mode-4 small camera corrections during a forward-only pin insertion.

This is not a second approach controller. The pre-pin pose must already be
aligned. Use the existing camera steering polarity, suppress optical jitter,
limit turn rate/acceleration, and stop if a small insertion corridor is lost.
There is no integrator, reverse, stationary turn or automatic recovery push.
"""
from __future__ import annotations

import math
from collections import deque
from statistics import median

from .marker_target import effective_tolerances, wrap_deg

MAX_SPEED_MPS = .005
MAX_TURN_DEG_S = .20
TURN_SLEW_DEG_S2 = .30
X_DEADBAND_MM = .30
YAW_DEADBAND_DEG = .25
X_GAIN_DEG_S_PER_MM = .08
YAW_GAIN_PER_S = .16
MAX_X_MM = 3.0
MAX_YAW_DEG = 2.0


class PinAlignmentError(RuntimeError):
    pass


def alignment_fields(target, measurement):
    """Keep errors relative to the same saved pre-pin pose, including wrap."""
    x_tolerance, _, yaw_tolerance = effective_tolerances(target)
    dx = (float(measurement['x_m']) - float(target['x_m'])) * 1000.
    dyaw = wrap_deg(float(measurement['yaw_deg']) - float(target['yaw_deg']))
    if not all(map(math.isfinite, (dx, dyaw))):
        raise ValueError('nonfinite pin alignment target/measurement')
    return dict(dx_mm=dx, dyaw_deg=dyaw, x_tolerance_mm=x_tolerance * 1000.,
                yaw_tolerance_deg=yaw_tolerance)


def validated_errors(sample):
    try:
        if sample.get('marker_target_mode') != 'marker_pin_insert' or not sample.get('valid'):
            raise ValueError('not a current mode-4 pose')
        values = tuple(float(sample[name]) for name in
                       ('dx_mm', 'dyaw_deg', 'x_tolerance_mm', 'yaw_tolerance_deg'))
        if not all(map(math.isfinite, values)) or min(values[2:]) <= 0:
            raise ValueError('invalid pose/tolerance')
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise PinAlignmentError('PIN_INSERT_ALIGNMENT_UNAVAILABLE: 현재 ΔX/각도 측정 없음') from exc
    dx, yaw, _, _ = values
    if abs(dx) > MAX_X_MM or abs(yaw) > MAX_YAW_DEG:
        raise PinAlignmentError(f'PIN_INSERT_ALIGNMENT_LIMIT: ΔX {dx:.3f}mm / Δ각도 {yaw:.3f}° · 정지')
    return values


def endpoint_aligned(sample):
    dx, yaw, xtol, ytol = validated_errors(sample)
    return abs(dx) <= xtol and abs(yaw) <= ytol


def _soft_deadband(value, band):
    return math.copysign(max(0., abs(value) - band), value)


class PinInsertionAlignment:
    def __init__(self):
        self.samples = deque(maxlen=5)
        self.last_key = None
        self.last_at = None
        self.last_frame_at = None
        self.dx = self.yaw = None
        self.turn_deg_s = 0.
        self.initial_error = None
        self.divergent_since = None

    def pause(self):
        # No turn command may be remembered across a camera/sensor pause.
        self.samples.clear()
        self.last_key = self.last_at = self.last_frame_at = None
        self.dx = self.yaw = None
        self.turn_deg_s = 0.
        self.divergent_since = None

    def update(self, sample, now):
        dx, yaw, xtol, ytol = validated_errors(sample)
        key = (sample['producer_id'], int(sample['seq']))
        if self.last_frame_at is not None and now - self.last_frame_at > .5:
            self.pause()
        if key == self.last_key:
            return math.radians(self.turn_deg_s) if len(self.samples) >= 3 else None
        if not self.samples and (abs(dx) > min(1.5, xtol) or abs(yaw) > min(1., ytol)):
            raise PinAlignmentError(f'PIN_INSERT_ENTRY_NOT_ALIGNED: 핀 진입 전 ΔX {dx:.3f}mm / Δ각도 {yaw:.3f}° · 재정렬 필요')
        self.last_key = key
        self.last_frame_at = now
        self.samples.append((dx, yaw))
        if len(self.samples) < 3:
            return None
        measured_x = median(x[0] for x in self.samples)
        measured_yaw = median(x[1] for x in self.samples)
        dt = .033 if self.last_at is None else max(0., min(.15, now - self.last_at))
        self.last_at = now
        alpha = 1. - math.exp(-dt / .20)
        self.dx = measured_x if self.dx is None else self.dx + alpha * (measured_x - self.dx)
        self.yaw = measured_yaw if self.yaw is None else self.yaw + alpha * (measured_yaw - self.yaw)
        # Existing mode-3 camera polarity is -1 for X and yaw. Keep corrections
        # much smaller than approach steering, with no minimum turn boost.
        raw_turn = (-X_GAIN_DEG_S_PER_MM * _soft_deadband(self.dx, X_DEADBAND_MM)
                    - YAW_GAIN_PER_S * _soft_deadband(self.yaw, YAW_DEADBAND_DEG))
        desired = max(-MAX_TURN_DEG_S, min(MAX_TURN_DEG_S, raw_turn))
        step = TURN_SLEW_DEG_S2 * dt
        self.turn_deg_s += max(-step, min(step, desired - self.turn_deg_s))
        if self.initial_error is None:
            self.initial_error = abs(self.dx), abs(self.yaw)
        divergent = (abs(self.dx) > self.initial_error[0] + .8
                     or abs(self.yaw) > self.initial_error[1] + .6)
        if divergent:
            if self.divergent_since is None:
                self.divergent_since = now
            elif now - self.divergent_since >= .5:
                raise PinAlignmentError('PIN_INSERT_ALIGNMENT_DIVERGING: 삽입 중 ΔX/각도 오차 확대 · 정지')
        else:
            self.divergent_since = None
        return math.radians(self.turn_deg_s)
