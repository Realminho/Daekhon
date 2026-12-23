"""Charging interlocks in controller-native m/s and rad/s, independent of UI units."""
from __future__ import annotations

import asyncio
import math


class RobotStopPending(RuntimeError):
    """Live motion has not settled yet; retry on the next status update."""


def native_motion(vehicle):
    position = getattr(vehicle, 'position_to_native', float)
    angle = getattr(vehicle, 'angle_to_native', float)
    values = [position(float(getattr(vehicle, k, 0.) or 0.))
              for k in ('_vx', '_vy', '_speed')]
    values.append(angle(float(getattr(vehicle, '_w', 0.) or 0.)))
    if not all(math.isfinite(v) for v in values):
        raise ValueError('non-finite velocity feedback')
    return tuple(values)


def robot_stopped(vehicle):
    try:
        return all(abs(v) <= limit for v, limit in zip(native_motion(vehicle), (.004, .004, .004, .02)))
    except (TypeError, ValueError, OverflowError):
        return False


def motion_detail(vehicle):
    try:
        vx, vy, speed, w = native_motion(vehicle)
        return f'vx={vx:.5f}m/s vy={vy:.5f}m/s speed={speed:.5f}m/s w={w:.5f}rad/s'
    except (TypeError, ValueError, OverflowError):
        return 'invalid velocity feedback'


async def wait_robot_stopped(vehicle, *, guard=lambda: None, timeout_s=3.):
    """Require two fresh API1005 stop samples on real clients; never issue motion.

    Lightweight integrations without a status service retain the cached check.
    An available service that fails or omits feedback must fail closed.
    """
    reader = getattr(getattr(vehicle, 'status_service', None), 'get_speed', None)
    loop = asyncio.get_running_loop()
    deadline = loop.time() + timeout_s
    stable = 0
    while True:
        guard()
        remaining = deadline - loop.time()
        if remaining <= 0:
            raise RobotStopPending('AMR_STOP_UNVERIFIED: ' + motion_detail(vehicle))
        if callable(reader):
            try:
                await asyncio.wait_for(reader(), timeout=remaining)
            except (TimeoutError, OSError, ValueError, RuntimeError, EOFError) as exc:
                raise RuntimeError(f'AMR_SPEED_FEEDBACK_FAILED/API1005: {type(exc).__name__}: {exc}') from exc
            guard()
        stable = stable + 1 if robot_stopped(vehicle) else 0
        if stable >= (2 if callable(reader) else 1):
            return
        await asyncio.sleep(min(.1, max(0., deadline - loop.time())))
