"""Independent incident tracking for SOC, telemetry and unconfirmed charging.

This module only reports. Recovery commands remain owned by the guarded charge
state machine; a warning never authorizes motion, DO5 changes or blind START.
"""

from .charge_watch_log import diagnostic_status, record

REPEAT_S = 120.
CHARGE_WARN_S = 60.
CHARGE_CRITICAL_S = 180.
TELEMETRY_CRITICAL_S = 60.


def supervise(manager, soc, now):
    vehicle = manager.client
    config = manager.config
    previous = getattr(manager, '_discharge_incidents', {})
    current = {}
    alerts = {}
    connected = vehicle.is_connected()
    enabled = bool(config.enabled)
    feedback = diagnostic_status(manager)
    do2, amr, charger = (feedback[k] for k in ('do2', 'amr', 'charger'))
    confirmed = (do2.get('fresh') and do2.get('state') is True and
                 amr.get('fresh') and amr.get('charging') is True and
                 charger.get('fresh') and charger.get('output_active') is True)
    def incident(key, condition, *, after, critical, message):
        if not condition:
            return
        old = previous.get(key, {})
        since = old.get('since', now)
        elapsed = max(0., now-since)
        level = 'CRITICAL' if elapsed >= critical else 'WARNING' if elapsed >= after else 'PENDING'
        current[key] = dict(since=since, level=level, next_at=old.get('next_at', 0.))
        if level == 'PENDING':
            return
        item = dict(code=key, severity=level, elapsed_s=round(elapsed,1),
                    soc=soc.get('value'), soc_fresh=bool(soc.get('fresh') and connected),
                    message=message)
        alerts[key] = item
        if old.get('level') != level or now >= old.get('next_at',0.):
            record(vehicle, 'DISCHARGE_ALERT', item)
            current[key]['next_at'] = now + REPEAT_S
    incident('AMR_STATE_UNAVAILABLE', enabled and (not connected or not soc.get('fresh')),
             after=15., critical=TELEMETRY_CRITICAL_S,
             message='AMR 최신 상태/SOC 미수신 · 자동충전 불가 위험 · 연결 복구 필요')
    # Intent remains active when SOC is low, even if a previous charging cycle
    # is IDLE. No rearm of operator STOP, EMC or departure is performed here.
    low = soc.get('fresh') and soc.get('band') == 'LOW' and connected
    demand = enabled and (low or bool(getattr(manager,'auto_cycle_active',False))) and soc.get('band') != 'HIGH'
    incident('CHARGE_UNCONFIRMED', demand and not confirmed,
             after=CHARGE_WARN_S, critical=CHARGE_CRITICAL_S,
             message='충전 필요 상태에서 실제 충전 장시간 미확인 · 원인별 복구/운영자 대응 필요')
    read = feedback['charger_read']
    incident('CHARGER_COMM_FAULT', demand and read.get('ok') is False and not charger.get('fresh'),
             after=CHARGE_WARN_S, critical=CHARGE_CRITICAL_S,
             message='19106 상태 조회 장기 실패 · 안전 확인 없는 START/STOP 금지 · 재조회 지속')
    # Independent ongoing reminders for critical SOC; no stale SOC as new value.
    value = soc.get('value')
    incident('BATTERY_CRITICAL', enabled and connected and soc.get('fresh') and value is not None and value <= 10 and not confirmed,
             after=0., critical=0., message='SOC 10% 이하 · 실제 충전 미확인 · 긴급 대응 필요')
    incident('BATTERY_DANGER', enabled and connected and soc.get('fresh') and value is not None and 10 < value <= 20 and not confirmed,
             after=0., critical=60., message='SOC 20% 이하 · 실제 충전 미확인 · 방전 위험')
    for key, old in previous.items():
        if key not in current and old.get('level') in {'WARNING','CRITICAL'}:
            record(vehicle, 'DISCHARGE_ALERT_CLEARED', dict(code=key, message='경고 조건 해제 · 현재 실상태 기준'))
    manager._discharge_incidents = current
    manager._discharge_alerts = alerts
