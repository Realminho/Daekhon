"""Summarize stationary camera frames and verify tight marker alignment."""
from __future__ import annotations

import asyncio
from collections import deque
import csv
import logging
import math
from statistics import median
import time

from .camera_cleanup import camera_thread_call
from .charge_log_view import time_kst
from .charge_motion import native_motion
from .marker_target import effective_tolerances, wrap_deg


CAPTURE_S = 0.8
MIN_SAMPLES = 8
MIN_SPAN_S = 0.20
FINAL_VERIFY_TIMEOUT_S = 2.0
REPORT_NAME = 'final_pose.csv'
AXES = ('dx_mm', 'dz_mm', 'dyaw_deg')
CSV_FIELDS = (
    'captured_at_kst', 'stage', 'quality', 'reason', 'marker_target_mode', 'window_source',
    'valid_frames', 'observed_frames', 'span_s',
    *AXES,
    *(f'{axis}_candidate_median' for axis in AXES),
    *(f'{axis}_trimmed_span' for axis in AXES),
    *(f'{axis}_raw_max_minus_min' for axis in AXES),
    *(f'{axis}_spread_limit' for axis in AXES),
)
_logger = logging.getLogger(__name__)


def frame_errors(target, measurement):
    """Use the saved camera target and this frame's strict optical pose."""
    if not target or not measurement or not measurement.get('angle_reliable') or measurement.get('display_held'):
        return None
    try:
        dx, dz = ((float(measurement[key]) - float(target[key])) * 1000. for key in ('x_m', 'z_m'))
        dyaw = wrap_deg(float(measurement['yaw_deg']) - float(target['yaw_deg']))
        xtol, ztol, yawtol = effective_tolerances(target)
    except (KeyError, TypeError, ValueError, OverflowError):
        return None
    if not all(math.isfinite(value) for value in (dx, dz, dyaw, xtol, ztol, yawtol)):
        return None
    return dict(dx_mm=dx, dz_mm=dz, dyaw_deg=dyaw,
                spread_limits=(xtol * 1000., ztol * 1000., yawtol))


def nearly_stopped(vehicle):
    try:
        return all(abs(value) <= limit for value, limit in zip(native_motion(vehicle), (.001, .001, .001, .005)))
    except (TypeError, ValueError, OverflowError):
        return False


class MarkerPoseWindow:
    def __init__(self):
        self.frames = deque(maxlen=60)

    def add(self, stamp, frame):
        self.frames.append((stamp, frame))
        while self.frames and self.frames[0][0] < stamp - CAPTURE_S:
            self.frames.popleft()

    def report(self, marker_mode, *, reason='', window_source='AT_ALIGNMENT_PASS',
               require_alignment=False):
        frames = [(stamp, value) for stamp, value in self.frames if value is not None]
        span = frames[-1][0] - frames[0][0] if frames else 0.
        result = dict(captured_at_kst=time_kst(time.time()), stage='CAMERA_ALIGNMENT_STOP',
                      marker_target_mode=marker_mode, window_source=window_source,
                      valid_frames=len(frames), observed_frames=len(self.frames), span_s=round(span, 3))
        if reason or len(frames) < MIN_SAMPLES or span < MIN_SPAN_S:
            return dict(result, quality='UNVERIFIED', reason=reason or 'TOO_FEW_FRESH_STRICT_PNP_FRAMES')
        if len(frames) / len(self.frames) < .75:
            return dict(result, quality='UNVERIFIED', reason='TOO_MANY_REJECTED_PNP_FRAMES')
        limits = frames[-1][1]['spread_limits']
        medians, spreads = [], []
        for axis, limit in zip(AXES, limits):
            values = [value[axis] for _, value in frames]
            if axis == 'dyaw_deg':
                anchor = values[-1]
                values = [anchor + wrap_deg(value - anchor) for value in values]
            center = median(values)
            if axis == 'dyaw_deg':
                center = wrap_deg(center)
            ordered = sorted(values)
            trim = max(1, len(ordered) // 10)
            spread = ordered[-trim-1] - ordered[trim]
            medians.append(center)
            spreads.append(spread)
            result.update({f'{axis}_candidate_median': round(center, 3), f'{axis}_spread_limit': round(limit, 3),
                           f'{axis}_trimmed_span': round(spread, 3),
                           f'{axis}_raw_max_minus_min': round(max(values) - min(values), 3)})
        if any(spread > limit for spread, limit in zip(spreads, limits)):
            return dict(result, quality='UNSTABLE', reason='PNP_SPREAD_OVER_TOLERANCE')
        if require_alignment:
            outside = [axis for axis, center, limit in zip(AXES, medians, limits)
                       if abs(center) > limit + 1e-9]
            if outside:
                return dict(result, quality='OUT_OF_TOLERANCE',
                            reason='FINAL_POSE_OUT_OF_TOLERANCE: ' + ', '.join(outside))
        return dict(result, quality='STABLE', reason='',
                    **{axis: round(center, 3) for axis, center in zip(AXES, medians)})


def write_report(directory, report):
    if directory is None:
        return
    path = directory / REPORT_NAME
    try:
        with path.open('a', encoding='utf-8-sig', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS)
            if stream.tell() == 0:
                writer.writeheader()
            writer.writerow(report)
    except OSError:
        _logger.exception('Could not save camera pose report in %s', directory)


async def collect_at_alignment_stop(vehicle, marker_mode, *, sample, can_measure, stop_at, duration_s):
    """Read queued frames from the still-open camera after the normal alignment STOP."""
    window = MarkerPoseWindow()
    report_from_stop = 'AFTER_ALIGNMENT_STOP'
    deadline = stop_at + duration_s
    last_stamp = stop_at
    first_frame_drained = False
    stationary_seen = False

    def still_confirmed(now):
        speed_at = getattr(vehicle, '_marker_pose_velocity_at', 0.)
        return stop_at < speed_at <= now and now - speed_at <= .5 and nearly_stopped(vehicle)

    while (now := time.monotonic()) < deadline:
        if not can_measure():
            return window.report(marker_mode, reason='CAMERA_MEASUREMENT_INTERRUPTED', window_source=report_from_stop)
        if still_confirmed(now):
            stationary_seen = True
            try:
                current = await camera_thread_call(sample)
            except Exception:
                _logger.exception('Stopped camera pose sample failed')
                return window.report(marker_mode, reason='CAMERA_FRAME_READ_FAILED', window_source=report_from_stop)
            if not can_measure() or not still_confirmed(time.monotonic()):
                return window.report(marker_mode, reason='STOP_OR_SAFETY_STATE_CHANGED', window_source=report_from_stop)
            if current is not None:
                stamp, pose = current
                if last_stamp < stamp <= deadline:
                    last_stamp = stamp
                    if first_frame_drained:
                        window.add(stamp, pose)
                    first_frame_drained = True  # The first queued frame may precede STOP.
        elif window.frames:
            return window.report(marker_mode, reason='STOP_OR_SAFETY_STATE_CHANGED', window_source=report_from_stop)
        await asyncio.sleep(.01)
    return window.report(marker_mode, reason='' if stationary_seen else 'FRESH_STOP_FEEDBACK_UNAVAILABLE',
                         window_source=report_from_stop)
