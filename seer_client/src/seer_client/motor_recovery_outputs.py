"""Preserve observed DO2/DO5 across a named motor recovery, never guess ON."""
import time
from collections.abc import Mapping

CHANNELS = (2, 5)
MAX_BASELINE_AGE_S = 5.


def retain_failed_dock_do2(vehicle, token):
    """An exact motor 0x2000 failure alone does not request charger relay OFF."""
    from .motor_soft_pulse import owns_stop
    if (getattr(vehicle,'_physical_emergency',False) is not False
            or getattr(vehicle,'_soft_emergency',False) is not False and not owns_stop(vehicle)
            or getattr(vehicle, '_blocked', False)
            or getattr(getattr(vehicle, 'auto_charge', None), '_external_departure_override', False)):
        return False
    recovery = getattr(vehicle, 'motor_recovery', None)
    if recovery is not None:
        if recovery.operator_stop_serial != token[1] or recovery.abort_requested:
            return False
        if recovery.fault_serial > token[0]:
            return True  # Alarm already cleared by the same incident's recovery.
        hold=getattr(vehicle,'_dock_motor_charger_hold',None)
        if (isinstance(hold,dict) and hold.get('armed') and hold.get('retained')
                and tuple(hold.get('token',()))==tuple(token)
                and hold.get('fault_serial')==recovery.fault_serial==token[0]):
            return True  # CP intent captured during this positively identified incident.
    from .motor_recovery import fault_motors, MotorRecoveryError, DEFAULT_MOTORS
    try:
        names = recovery._names() if recovery is not None else DEFAULT_MOTORS
        return bool(fault_motors(getattr(vehicle, '_controller_alarms', {}), names))
    except MotorRecoveryError:
        return False


def read_outputs(payload):
    raw = payload.get('DO', payload.get('do')) if isinstance(payload, Mapping) else None
    if not isinstance(raw, list):
        return {}
    result, seen = {}, set()
    for index, item in enumerate(raw):
        if isinstance(item, Mapping):
            channel, value = item.get('id'), item.get('status')
            valid = item.get('valid', True) is True
        else:
            channel, value, valid = index, item, True
        if type(channel) is not int or channel not in CHANNELS:
            continue
        if channel in seen:
            result.pop(channel, None)
            continue
        seen.add(channel)
        if valid and (type(value) is bool or type(value) is int and value in (0, 1)):
            result[channel] = bool(value)
    return result


class MotorRecoveryOutputs:
    def __init__(self, recovery):
        self.recovery = recovery
        self.observed = {}
        self.targets = {}
        self.active = False
        self.restoring = False
        self.ignored = 0

    @property
    def client(self):
        return self.recovery.client

    def allowed(self):
        c = self.client
        return (not self.recovery.abort_requested and not self.recovery._closing
                and getattr(c, '_physical_emergency', None) is False
                and (getattr(c, '_soft_emergency', None) is False or self._owns_pulse())
                and not getattr(c, '_blocked', False))

    def _owns_pulse(self):
        from .motor_soft_pulse import owns_stop
        return owns_stop(self.client)

    def observe(self, payload):
        c = self.client
        if (self.active or getattr(c, '_motor_fault_present', False)
                or getattr(c, '_motor_recovery_hold', False)
                or any(getattr(c, key, None) is True for key in
                       ('_physical_emergency', '_soft_emergency', '_driver_emergency'))):
            return
        now = time.monotonic()
        for channel, value in read_outputs(payload).items():
            self.observed[channel] = (value, now)

    def publish(self, state, **extra):
        self.client._motor_recovery_status['io_preservation'] = dict(
            state=state, targets={str(k): v for k, v in self.targets.items()},
            ignored_changes=self.ignored, **extra)

    def begin(self):
        now = time.monotonic()
        self.targets = {k: value for k, (value, stamp) in self.observed.items()
                        if 0. <= now - stamp <= MAX_BASELINE_AGE_S}
        self.active, self.ignored = True, 0
        self.publish('HOLDING', source='last_healthy_controller_feedback')

    async def capture_missing(self):
        if len(self.targets) == len(CHANNELS):
            return
        # No saved state is invented. Missing channels use only fresh API1013.
        payload = await self.recovery._command('query_io')
        actual = read_outputs(payload)
        for channel, value in actual.items():
            self.targets.setdefault(channel, value)
        self.publish('HOLDING' if self.targets else 'NO_BASELINE',
                     source='healthy_feedback_then_API1013',
                     unknown_channels=[c for c in CHANNELS if c not in self.targets])

    def suppress(self, body, *, stale=False):
        if (not self.active and not stale) or not self.allowed():
            return None
        channel, desired = body.get('id'), body.get('status')
        try:
            channel = int(channel)
        except (TypeError, ValueError):
            return None
        if type(desired) is int and desired in (0, 1):
            desired = bool(desired)
        if isinstance(desired, str) and desired.strip().lower() in ('true', 'false', '0', '1'):
            desired = desired.strip().lower() in ('true', '1')
        if channel==2:
            from .dock_charge_policy import motor_decision,mark_high_stop
            decision=motor_decision(self.client)
            if decision=='STOP_HIGH':mark_high_stop(self.client)
            elif decision=='STOP_END':self.targets[2]=False
            if desired is True and decision in {'STOP_HIGH','STOP_END','WAIT_SOC'}:
                return dict(ret_code=0,ignored=True,reason='MOTOR_CHARGE_POLICY_'+decision,
                    id=2,requested_status=True,retained_status=False if decision!='WAIT_SOC' else None)
        if self.restoring and self.recovery.owns_current_task():return None
        if channel not in self.targets or type(desired) is not bool or desired is self.targets[channel]:
            return None
        self.ignored += 1
        self.publish('HOLDING', last_ignored=dict(id=channel, requested_status=desired))
        return dict(ret_code=0, ignored=True, reason='MOTOR_RECOVERY_IO_HOLD',
                    id=channel, requested_status=desired, retained_status=self.targets[channel])

    async def restore(self):
        if self.targets.get(2) is True:
            from .dock_charge_policy import refresh_soc,mark_high_stop
            decision=await refresh_soc(self.client)
            if decision=='STOP_HIGH':mark_high_stop(self.client);self.targets[2]=False
            elif decision=='STOP_END':self.targets[2]=False
            elif decision=='WAIT_SOC':
                self.targets.pop(2,None) # Keep DO5 restoration; DO2/START waits for fresh SOC.
        if not self.targets:
            self.publish('NO_BASELINE', unknown_channels=list(CHANNELS))
            return
        for attempt in range(1, 4):
            if not self.allowed():
                raise RuntimeError('DO2/DO5 유지 중 사용자 정지/비상정지/BLOCKED · 출력 재활성화 중단')
            # A real physical/software stop observed immediately before a DO
            # write always wins. Driver stop must already have cleared.
            await self.recovery._check_estop()
            payload = await self.recovery._command('query_io')
            self.client.io.cache.update(payload)
            actual = read_outputs(payload)
            missing = [k for k, v in self.targets.items() if actual.get(k) is not v]
            self.publish('VERIFYING', actual={str(k): v for k, v in actual.items()}, attempt=attempt)
            if not missing:
                manager = getattr(self.client, 'auto_charge', None)
                config = getattr(manager, 'config', None)
                for channel, attr, config_key in ((2, '_charge_do_state', 'charge_do'),
                                                   (5, '_dock_signal_state', 'docked_signal_do')):
                    if manager is not None and getattr(config, config_key, channel) == channel and channel in self.targets:
                        setattr(manager, attr, self.targets[channel])
                self.publish('VERIFIED', actual={str(k): v for k, v in actual.items()}, attempt=attempt)
                return
            if attempt == 3:
                break
            self.restoring = True
            try:
                for channel in missing:
                    # Never infer OFF/ON from missing/invalid I/O feedback.
                    if channel not in actual:
                        continue
                    await self.recovery._check_estop()
                    if not self.allowed():
                        raise RuntimeError('DO2/DO5 재확인 중 사용자 정지 · 출력 변경 중단')
                    if channel==2 and self.targets[channel] is True and actual[channel] is False:
                        from .dock_motor_charger_hold import note_do2_reassertion
                        note_do2_reassertion(self.client)
                    await self.recovery._command('set_do', id=channel, status=self.targets[channel])
            finally:
                self.restoring = False
        self.publish('UNCONFIRMED', actual={str(k): v for k, v in actual.items()})
        raise RuntimeError('DO2/DO5 현재 상태 유지 실출력 미확인 · API1013/6001 및 컨트롤러 EMC 출력 연동 설정 확인')

    def finish(self):
        self.active, self.restoring = False, False
