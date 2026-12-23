"""Restart an unconfirmed Low-SOC charge in place at the configured VDA CP."""

import time

from .charge_feedback import charging_sample, read_charging
from .charge_watch_log import ACTIVE_CHARGE_TIMEOUT_S, diagnostic_status, record
from .dock_coordination import active, snapshot, update_cp_charge_phase
from .operator_charge_start import emergency_inputs
from .vda_position import state_sample

REARM_COOLDOWN_S = 120.
REARM_MAX_COOLDOWN_S = 300.


def cancel(manager):
    manager._low_soc_cp_retry_pending = None
    manager._low_soc_cp_no_charge_since = None
    manager._low_soc_cp_retry_scope = None
    manager._low_soc_cp_rearm_at = 0.
    manager._low_soc_cp_rearm_count = 0


async def tick(manager, *, at_cp):
    """Retire only the charging cycle; the docking and DO5 state stay owned."""
    client = manager.client
    config = manager.config
    cp = str(config.charge_cp).strip()
    scope = (cp, config.charger_ip, manager._external_departure_serial,
             snapshot(client).get('session'))
    pending = getattr(manager, '_low_soc_cp_retry_pending', None)
    if pending and pending['scope'] != scope:
        cancel(manager)
        pending = None
    if not config.charger_ip or active(client) or (
            manager._dock_charge_task is not None and not manager._dock_charge_task.done()):
        manager._low_soc_cp_no_charge_since = None
        return False

    soc = float(client._battery)  # The caller already required fresh, valid SOC.
    if soc > config.low_soc:
        manager._low_soc_cp_no_charge_since = None
        if pending:
            # SOC recovered during the IDLE transition. Hand back the same
            # live session so the ordinary above-Low recovery owns the next step.
            manager._low_soc_cp_retry_pending = None
            manager._auto_cycle_active = True
            manager._cp_charge_started = pending['cp_charge_started']
        return False

    vda = state_sample(client)
    node = str(vda.get('last_node_id') or '').strip() if vda is not None else ''
    if not at_cp or vda is None or vda.get('driving') is not False or node.casefold() != cp.casefold():
        manager._low_soc_cp_no_charge_since = None
        if pending and (vda is None or not node):
            manager._set_decision_reason('Low SOC · 새 직접 충전 전 VDA 충전 위치 재확인 대기')
            return True
        if pending:
            cancel(manager)
        return False

    emergency = emergency_inputs(client)
    stationary_emc = emergency if any(value is True for value in emergency) else None
    if pending:
        if (not await manager._cp_task_ready()
                or manager._cp_charge_block_reason(stationary_emc=stationary_emc)):
            manager._set_decision_reason('Low SOC · 새 직접 충전 전 정지/안전 상태 재확인 대기')
            return True
        if float(client._battery) > config.low_soc:
            manager._low_soc_cp_retry_pending = None
            manager._auto_cycle_active = True
            manager._cp_charge_started = pending['cp_charge_started']
            return False
        from .cp_charge_position import arm
        from .verified_charge_keep import tick as reconcile_charge
        arm(manager)
        manager._low_soc_cp_retry_pending = None
        manager._auto_cycle_active = manager._cp_charge_started = True
        message = f'Low SOC · {cp}에서 DO2 실출력 확인 후 직접 충전 재시작'
        update_cp_charge_phase(client, 'CHARGE_CONFIRMING', message)
        record(client, 'LOW_SOC_CP_RESTART', dict(state='RESTART', message=message))
        await reconcile_charge(manager, stationary_emc=stationary_emc, cp_cycle_restart=True)
        manager._set_decision_reason('Low SOC 직접 충전 재시작 · ' + getattr(manager, '_charge_keep_status', message))
        return True

    if not manager._auto_cycle_active:
        manager._low_soc_cp_no_charge_since = None
        return False
    previous_scope = getattr(manager, '_low_soc_cp_retry_scope', None)
    if previous_scope == scope:
        # Retain ordinary START/STOP and TCP backoff. Do not repeatedly reset
        # the cycle merely because the charger is unreachable.
        if (time.monotonic() < getattr(manager, '_low_soc_cp_rearm_at', float('inf'))
                or time.monotonic() < getattr(manager, '_charge_keep_charger_read_at', 0.)):
            manager._low_soc_cp_no_charge_since = None
            return False
        feedback = diagnostic_status(manager)
        if not (feedback['charger'].get('fresh') and feedback['charger'].get('output_active') is False):
            manager._low_soc_cp_no_charge_since = None
            return False
    elif previous_scope is not None:
        manager._low_soc_cp_rearm_count = 0
    charging = charging_sample(client)
    charger = diagnostic_status(manager)['charger']
    no_charge = charging is False or (charger.get('fresh') and charger.get('output_active') is False)
    if not no_charge or not manager._robot_stopped():
        manager._low_soc_cp_no_charge_since = None
        return False
    now = time.monotonic()
    wait = getattr(manager, '_low_soc_cp_no_charge_since', None)
    if wait is None or wait[0] != scope:
        manager._low_soc_cp_no_charge_since = (scope, now)
        return False
    elapsed = now - wait[1]
    if elapsed < ACTIVE_CHARGE_TIMEOUT_S:
        return False
    try:
        current_charge = await read_charging(client)
    except (OSError, RuntimeError, ValueError):
        return False
    if (current_charge is None
            or (current_charge is True and not (charger.get('fresh') and charger.get('output_active') is False))):
        manager._low_soc_cp_no_charge_since = None
        return False
    if (not await manager._cp_task_ready()
            or manager._cp_charge_block_reason(stationary_emc=stationary_emc)
            or float(client._battery) > config.low_soc):
        return False
    manager._low_soc_cp_retry_scope = scope
    count = getattr(manager, '_low_soc_cp_rearm_count', 0) + 1
    manager._low_soc_cp_rearm_count = count
    manager._low_soc_cp_rearm_at = time.monotonic() + min(REARM_MAX_COOLDOWN_S, REARM_COOLDOWN_S * count)
    manager._low_soc_cp_retry_pending = dict(scope=scope, cp_charge_started=manager._cp_charge_started)
    manager._low_soc_cp_no_charge_since = None
    manager._auto_cycle_active = manager._cp_charge_started = False
    manager._charge_start_attempt = None
    manager._charge_start_result = {}
    message = f'{cp} · Low SOC 이하에서 실제 충전 {elapsed:.1f}초 미확인 · 충전 사이클 IDLE 초기화'
    update_cp_charge_phase(client, 'IDLE', message)
    manager._set_decision_reason(message)
    record(client, 'LOW_SOC_CP_RESTART', dict(state='IDLE', elapsed_s=round(elapsed, 1), attempt=count, message=message))
    return True
