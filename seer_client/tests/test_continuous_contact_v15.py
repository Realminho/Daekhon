"""A fake chassis with startup acceleration and real async scheduling only."""
import asyncio
import math
import time
from types import SimpleNamespace

import pytest

import seer_client.continuous_contact as continuous
from seer_client.marker_charge_observer import begin_mode3_dz_producer, publish_mode3_dz_frame


class Chassis:
    def __init__(self, *, mode='', never_charging=False, speed=.02, goal=-19.5):
        self.mode, self.never_charging, self.speed, self.goal = mode, never_charging, speed, goal
        self._emergency = self._blocked = self._charging = False
        self._dock_charge_in_progress = self._dock_charge_camera_aligned = True
        self._charging_status_seq = self._charging_last_true_seq = 0
        self.auto_charge = SimpleNamespace(_external_departure_override=False)
        self.control = SimpleNamespace(drive_native=self.drive_native)
        self.io = SimpleNamespace(set_do=self.set_do)
        self.events, self.diagnostics = [], {}
        self.do2_read_at = []
        self.count = 0
        self.imu_count = 0
        self.current_v = 0.
        self.lease_end = 0.
        self.started = None
        self.dz = -15. if goal <= -19.5 else goal + 1.
        self.forward, self.stopped = asyncio.Event(), asyncio.Event()
        self.target = {'x_m': 0., 'y_m': 0., 'z_m': .12, 'yaw_deg': 0., 'tag_id': 4}
        self.detection = SimpleNamespace(corners_px=[[20, 20], [80, 20], [80, 80], [20, 80]],
                                        angle_reliable=True, reprojection_error_px=1., tag_id=4)
        begin_mode3_dz_producer(self, action_id='dock', producer_id='camera', target=self.target,
                                marker_target_mode='marker_charge_creep')
        self.publish_frame()

    def publish_frame(self):
        measurement = {'x_m': 0., 'y_m': 0., 'z_m': .12 + self.dz / 1000.,
                       'yaw_deg': 0., 'angle_reliable': True}
        if self.mode == 'camera_missing' and self.count >= 2 or self.mode == 'camera_initial_missing':
            measurement = None
        publish_mode3_dz_frame(self, action_id='dock', producer_id='camera', target=self.target,
            measurement=measurement, detection=self.detection, frame_shape=(240, 320, 3))

    async def frames(self):
        last = time.monotonic()
        while True:
            await asyncio.sleep(.02)
            now = time.monotonic()
            if self.current_v and now >= self.lease_end:
                self.events.append(('lease_expired', now, {}))
                self.current_v = 0.
                self.started = None
            # Wheels only overcome startup acceleration if commands remain
            # positive for >=120ms. Renewals retain that continuous interval.
            if self.current_v and now < self.lease_end and self.started is not None and now - self.started >= .12:
                self.dz -= self.current_v * (now - last) * 1000.
            last = now
            if self.mode == 'session_change' and self.count >= 2:
                begin_mode3_dz_producer(self, action_id='dock', producer_id='replacement',
                    target=self.target, marker_target_mode='marker_charge_creep')
                self.mode = 'session_changed'
            self.publish_frame()

    async def read_imu_heading_rad(self):
        self.imu_count += 1
        if self.mode == 'imu_slow' and self.count >= 2:
            await asyncio.Event().wait()
        if self.mode == 'imu_deviation' and self.count >= 1:
            return math.radians(2.1)
        return 0.

    async def check_do2(self):
        if self.mode == 'do2_slow' and self.count >= 2:
            await asyncio.Event().wait()
        self.do2_read_at.append(time.monotonic())
        return not (self.mode == 'do2_off' and self.count >= 2)

    async def drive_native(self, **kwargs):
        assert kwargs['vx_mps'] > 0, 'healthy continuous renewals must not insert zero pulses'
        assert kwargs['duration_ms'] == 450
        self.count += 1
        self.events.append(('forward', time.monotonic(), dict(kwargs)))
        if not self.current_v:
            self.started = time.monotonic()
        self.current_v = kwargs['vx_mps']
        self.lease_end = time.monotonic() + kwargs['duration_ms'] / 1000.
        self.forward.set()
        if self.count == 2 and not self.never_charging:
            self._charging = True
            self._charging_status_seq += 1
            self._charging_last_true_seq = self._charging_status_seq
            self.events.append(('charging_true', time.monotonic(), {}))
        if self.mode == 'charging_flaps' and self.count == 3:
            self._charging = False
            self._charging_status_seq += 1
            self.events.append(('charging_false', time.monotonic(), {}))
        if self.mode == 'emergency' and self.count == 2:
            self._emergency = True
        if self.mode == 'blocked' and self.count == 2:
            self._blocked = True
        if self.mode == 'ack_blocked' and self.count == 2:
            try:
                await asyncio.Event().wait()
            except asyncio.CancelledError:
                self.events.append(('forward_cancel', time.monotonic(), {}))
                raise
        if self.mode == 'reject' and self.count == 2:
            return {'ret_code': 52204}
        if self.mode == 'slow_healthy_ack':
            await asyncio.sleep(.30)
        return {}

    async def send_command(self, command, **kwargs):
        assert command == 'stop'
        self.events.append(('stop', time.monotonic(), dict(kwargs)))
        self.current_v = 0.
        self.started = None
        self.stopped.set()
        return {}

    async def set_do(self, pin, on):
        assert pin == 2 and on is True
        self.events.append(('do2_on', time.monotonic(), {}))
        return {}

    async def run(self, *, check_charger=None):
        deadline = time.monotonic() + 4.5
        frames = asyncio.create_task(self.frames())
        try:
            return await continuous.run_continuous_contact(self, action_id='dock', baseline_seq=0,
                target_dz_mm=self.goal, speed_mps=self.speed, reference_yaw_rad=0.,
                remaining=lambda: deadline - time.monotonic(), check_do2=self.check_do2,
                diagnostics=self.diagnostics, publish=lambda *args: None,
                timeout_error=lambda: RuntimeError('CONTACT_PUSH_TIMEOUT: test deadline'),
                check_charger=check_charger)
        finally:
            frames.cancel()
            try:
                await frames
            except asyncio.CancelledError:
                pass


@pytest.mark.asyncio
async def test_healthy_charging_transition_keeps_same_velocity_stream_until_goal():
    robot = Chassis()
    result = await robot.run()
    kinds = [e[0] for e in robot.events]
    transition = kinds.index('charging_true')
    final = kinds.index('stop')
    assert transition < final and 'forward' in kinds[transition + 1:final]
    assert kinds.count('stop') == 1
    assert all(e[2]['vx_mps'] == .02 for e in robot.events if e[0] == 'forward')
    assert result['dz_mm'] <= -19.5
    assert robot.diagnostics['charging_latch_stop_count'] == 0
    assert robot.diagnostics['charging_transition_kept_stream']
    assert robot.diagnostics['post_charge_dz_confirmation_count'] >= 2
    assert robot.diagnostics['motion_refresh_count'] >= 3


@pytest.mark.asyncio
async def test_goal_applies_before_charging_true_and_stops_with_false_charge():
    robot = Chassis(never_charging=True)
    result = await robot.run()
    assert result['dz_mm'] <= -19.5
    assert not robot._charging
    assert not robot.diagnostics.get('charging_contact_seen', False)
    assert robot.events[-1][0] == 'stop'


@pytest.mark.asyncio
async def test_configured_speed_is_constant_from_first_forward_regardless_of_charge():
    robot = Chassis(mode='charging_flaps', speed=.005, goal=-18.5)
    result = await robot.run()
    assert result['dz_mm'] <= -18.5
    assert all(e[2]['vx_mps'] == .005 for e in robot.events if e[0] == 'forward')
    assert not robot._charging
    assert sum(e[0] == 'stop' for e in robot.events) == 1


@pytest.mark.asyncio
@pytest.mark.parametrize('mode, message', [
    ('emergency', 'SAFETY_STOP'), ('blocked', 'SAFETY_STOP'),
    ('imu_deviation', 'IMU_DEVIATION'), ('do2_off', 'DO2_RECOVERY_FAILED'),
    ('session_change', 'SESSION_CHANGED'), ('reject', 'MOTION_UNCONFIRMED'),
])
async def test_failure_stops_and_never_leaves_a_late_positive_after_stop(mode, message):
    robot = Chassis(mode=mode, goal=-50.)
    with pytest.raises(RuntimeError, match=message):
        await robot.run()
    assert robot.events[-1][0] == 'stop'
    first_stop = next(i for i, e in enumerate(robot.events) if e[0] == 'stop')
    assert not any(e[0] == 'forward' for e in robot.events[first_stop + 1:])


@pytest.mark.asyncio
@pytest.mark.parametrize('mode', ['imu_slow', 'do2_slow'])
async def test_slow_state_feedback_cannot_hold_motor_on_for_ten_seconds(mode):
    robot = Chassis(mode=mode, goal=-50.)
    started = time.monotonic()
    with pytest.raises(RuntimeError, match='IMU_RECOVERY_FAILED|DO2_RECOVERY_FAILED'):
        await robot.run()
    assert time.monotonic() - started < 4.3
    assert robot.events[-1][0] == 'stop'


@pytest.mark.asyncio
async def test_lost_camera_causes_stop_before_waiting_for_reacquisition():
    robot = Chassis(mode='camera_missing', goal=-50.)
    task = asyncio.create_task(robot.run())
    await asyncio.wait_for(robot.stopped.wait(), timeout=1.)
    first_count = robot.count
    await asyncio.sleep(.10)
    assert robot.count == first_count
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert robot.events[-1][0] == 'stop'


@pytest.mark.asyncio
async def test_initial_missing_camera_never_enables_motion():
    robot = Chassis(mode='camera_initial_missing')
    task = asyncio.create_task(robot.run())
    await asyncio.sleep(.12)
    assert robot.count == 0
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert robot.events[-1][0] == 'stop'


@pytest.mark.asyncio
async def test_cancel_in_flight_aborts_then_drains_positive_before_native_stop(monkeypatch):
    robot = Chassis(mode='ack_blocked', goal=-50.)
    monkeypatch.setattr(continuous, '_abort_control',
                        lambda vehicle: robot.events.append(('abort', time.monotonic(), {})))
    task = asyncio.create_task(robot.run())
    while robot.count < 2:
        await asyncio.sleep(.01)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    kinds = [e[0] for e in robot.events]
    assert kinds.index('abort') < kinds.index('forward_cancel') < kinds.index('stop')
    assert kinds[-1] == 'stop'


@pytest.mark.asyncio
async def test_uncertain_positive_ack_stops_without_motion_replay(monkeypatch):
    robot = Chassis(mode='ack_blocked', goal=-50.)
    monkeypatch.setattr(continuous, '_abort_control',
                        lambda vehicle: robot.events.append(('abort', time.monotonic(), {})))
    with pytest.raises(RuntimeError, match='MOTION_UNCONFIRMED'):
        await robot.run()
    assert robot.count == 2
    kinds = [e[0] for e in robot.events]
    assert kinds.index('abort') < kinds.index('forward_cancel') < kinds.index('stop')


@pytest.mark.asyncio
async def test_three_hundred_ms_healthy_ack_still_renews_before_lease_expires():
    robot = Chassis(mode='slow_healthy_ack', goal=-35.)
    result = await robot.run()
    assert result['dz_mm'] <= -35.
    assert robot.count >= 3
    assert not any(e[0] == 'lease_expired' for e in robot.events)
    assert continuous.CONTROL_ACK_BUDGET_S < continuous.LEASE_MS / 1000.
    forward_times = [e[1] for e in robot.events if e[0] == 'forward']
    assert all(b - a < .45 for a, b in zip(forward_times, forward_times[1:]))


@pytest.mark.asyncio
async def test_completion_requires_a_new_do2_response_after_goal_stop():
    robot = Chassis()
    await robot.run()
    stop_at = next(e[1] for e in robot.events if e[0] == 'stop')
    assert any(stamp >= stop_at for stamp in robot.do2_read_at)
    assert robot.diagnostics['post_stop_do2_confirmed']


@pytest.mark.asyncio
async def test_already_at_goal_with_charging_false_stays_stopped():
    robot = Chassis(never_charging=True)
    robot.dz = -20.
    robot.publish_frame()
    result = await robot.run()
    assert result['dz_mm'] <= -19.5
    assert robot.count == 0
    assert not robot._charging
    assert sum(e[0] == 'stop' for e in robot.events) == 1
