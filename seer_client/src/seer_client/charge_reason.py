"""Turn charge evidence into operator-facing reasons without inferring a fault cause."""

from collections.abc import Mapping
import math


def _map(value):
    return value if isinstance(value, Mapping) else {}


def _current(physical):
    try:
        value = float(physical.get('output_current'))
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _evidence(context, detail):
    charger = _map(context.get('charger'))
    do2 = _map(context.get('do2'))
    amr = _map(context.get('amr_charge'))
    physical = _map(detail.get('charger'))
    if charger:
        physical = _map(charger.get('status')) if charger.get('fresh') else {}
    actual_do2 = detail.get('do2', detail.get('do_state', do2.get('state') if do2.get('fresh') else None))
    amr_charging = detail.get('amr_charging', amr.get('charging') if amr.get('fresh') else None)
    return actual_do2, amr_charging, physical


def _stop_recheck(detail, context):
    physical = _map(detail.get('charger_readback'))
    if not physical:
        charger = _map(context.get('charger'))
        physical = _map(charger.get('status')) if charger.get('fresh') else {}
    current = _current(physical)
    if current is not None and current > .3:
        message = f'High SOC로 충전이 꺼진 뒤 충전기 출력이 {current:g} A로 다시 감지됐습니다.'
        mode = physical.get('is_manual')
        if type(mode) is bool:
            message += ' 충전기 실모드는 ' + ('수동입니다.' if mode else '자동입니다.')
        last = _map(context.get('charger_last_control'))
        if last.get('action') == 'start_charge' and last.get('acknowledged') is True:
            sources = {'WEBUI_CHARGE_START':'WebUI 수동 충전 요청', 'AUTO_CHARGE':'자동충전',
                       'MOTOR_CHARGE_RESTORE':'모터 복구 후 충전 복원'}
            source = sources.get(last.get('source'), '요청 경로 미확인')
            message += f' 직전 START 수락 기록이 있습니다 ({source}).'
        else:
            charger = _map(context.get('charger'))
            if charger.get('fresh') and _map(charger.get('init_status')).get('start_charging') is True:
                message += ' 충전기에도 START 기록이 남아 있습니다.'
            message += ' 재출력을 시작한 주체는 미확인입니다.'
        return 'High SOC 이후 전류 재출력', message + ' 충전을 다시 중단하도록 요청합니다.'
    if detail.get('charger_stopped') is True and physical.get('is_manual') is True:
        return ('충전기 모드 재확인',
                'High SOC로 전류가 꺼진 상태에서 충전기가 수동 모드로 바뀌었습니다. STOP과 자동 모드를 다시 확인합니다.')
    return ('High SOC 종료 재확인',
            'High SOC로 충전을 종료한 뒤 충전기 상태가 바뀌었습니다. 출력 중단과 자동 모드를 다시 확인합니다.')


def _high_watch(detail, context):
    state = detail.get('state')
    if state == 'VERIFIED':
        return '충전 중단 확인', 'High SOC 조건으로 충전이 꺼진 것을 확인했습니다. DO2는 OFF입니다.'
    if state not in {'WAIT_RETRY', 'WAIT_VERIFY', 'WAIT_AMR_FEEDBACK', 'WAIT_MOTOR_RECOVERY'}:
        return None
    do2, amr, physical = _evidence(context, detail)
    current = _current(physical)
    conditions = []
    if do2 is True:
        conditions.append('DO2가 여전히 ON입니다.')
    elif do2 is None:
        conditions.append('DO2가 실제로 OFF인지 확인되지 않았습니다.')
    if current is not None and current > .3:
        conditions.append(f'충전기에서 {current:g} A가 계속 흐릅니다.')
    if amr is True:
        conditions.append('AMR 충전 신호가 아직 켜져 있습니다.')
    if state == 'WAIT_RETRY':
        conditions.append('통신 또는 제어 오류가 발생했습니다.')
    elif state == 'WAIT_MOTOR_RECOVERY':
        conditions.append('모터 복구가 끝나면 충전기 자동 모드를 다시 확인합니다.')
    if '자동모드 복귀 실패' in (detail.get('message') or ''):
        conditions.append('충전기가 자동 모드로 복귀했는지 확인되지 않았습니다.')
    if not conditions:
        conditions.append('충전기와 AMR의 종료 상태를 다시 확인하고 있습니다.')
    return ('충전 중단 재시도', 'High SOC로 충전 중단을 요청했습니다. ' + ' '.join(conditions))


def _live_charge(detail, context, low):
    state = detail.get('state')
    do2, amr, physical = _evidence(context, detail)
    current = _current(physical)
    prefix = 'Low SOC 이하에서 충전을 시도했습니다. ' if low else ''
    if state == 'CHARGING':
        evidence = 'AMR 충전 신호가 확인됐습니다.'
        if do2 is True and current is not None and current > .3:
            evidence = f'DO2 ON, AMR 충전 신호와 충전기 출력 {current:g} A가 확인됐습니다.'
        return '충전 확인', ('Low SOC 이하에서 요청한 ' if low else '') + '충전이 시작됐습니다. ' + evidence
    if state == 'WAIT_CHARGER_STATUS':
        return '충전기 통신 복구 대기', str(detail.get('message') or '충전기 상태 조회를 다시 시도합니다.')
    if state == 'RECOVERING_NO_OUTPUT' or detail.get('recovery') == 'MANUAL_NO_OUTPUT':
        return '충전기 무출력 복구', str(detail.get('message') or 'START 수락 후 무출력 상태를 확인했습니다.')
    if state not in {'START_REQUESTED', 'CHARGE_LOST', 'WAIT_AMR_FEEDBACK', 'WAIT_RETRY',
                     'WAIT_CHARGER_LOCK', 'PAUSED'}:
        return None
    message = detail.get('message') or '충전기 출력과 AMR 상태를 다시 확인하고 있습니다.'
    if state == 'PAUSED' and 'DO2 ON 실출력' in message:
        return 'DO2 확인 대기', prefix + 'DO2가 실제로 ON인지 확인되지 않아 충전기 START를 보류했습니다.'
    last = _map(context.get('charger_last_control'))
    accepted = state == 'START_REQUESTED' or (
        last.get('action') == 'start_charge' and last.get('acknowledged') is True and last.get('fresh') is True)
    if do2 is True and accepted:
        prefix += 'DO2 ON과 충전기의 START 수락이 확인됐습니다. '
    elif do2 is True:
        prefix += 'DO2는 ON입니다. '
    if current is not None and abs(current) <= .3 and do2 is True:
        signal = 'AMR 충전 신호는 ' + ('ON' if amr else 'OFF') + '입니다. ' if type(amr) is bool else ''
        charger_signal = next((physical[name] for name in ('charging_signal','is_charging','charging','charging_status')
                               if type(physical.get(name)) is bool), None)
        if charger_signal is True:
            signal = '충전기도 충전 신호를 ON으로 보고했습니다. ' + signal
        return ('충전 시작 미확인', prefix + f'충전기 출력이 {current:g} A입니다. '
                + signal + '실제 충전 전류가 확인될 때까지 재확인합니다.')
    if current is not None and current > .3 and amr is False:
        return ('충전 시작 미확인', prefix + f'충전기에서 {current:g} A가 흐르지만 AMR 충전 신호는 OFF입니다.')
    if state == 'START_REQUESTED':
        return '충전 시작 요청 수락', prefix + '충전기 출력 전류와 AMR 충전 신호를 확인 중입니다.'
    return '충전 시작 대기', prefix + message


def _comm_issue(detail):
    stage = str(detail.get('stage') or '')
    if 'timeout' in str(detail.get('error') or '').lower() or detail.get('error_type') == 'TimeoutError':
        return ' 충전기 연결 시간이 초과됐습니다.' if stage == 'CONNECTING' else ' 응답 대기 시간이 초과됐습니다.'
    code = detail.get('ret_code')
    if code not in (None, 0, '0'):
        return f' 충전기 응답 코드는 {code}입니다.'
    return ''


def _charger_comm(record, detail, context, low):
    action = detail.get('action')
    source = record.get('source')
    if action == 'getStatus':
        if detail.get('read_success') is True:
            if detail.get('output_transition') == 'OUTPUT_STARTED':
                if source == 'HIGH_SOC':
                    return ('충전기 전류 감지',
                            'High SOC로 충전 종료를 감시하던 중 충전기에서 전류가 다시 흐르기 시작했습니다.')
                return '충전기 전류 확인', '충전기 출력 전류가 흐르기 시작했습니다. AMR 충전 신호를 확인합니다.'
            if detail.get('output_transition') == 'OUTPUT_STOPPED':
                return '충전기 출력 중단 감지', '충전기 출력 전류가 끊겼습니다. AMR 충전 신호를 확인합니다.'
            if detail.get('read_recovered'):
                return '충전기 상태 조회 복구', '이전 조회 실패 이후 충전기의 현재 상태를 다시 확인했습니다.'
            return None
        return '충전기 상태 조회 실패', _get_status_failure(detail)
    if action == 'start_charge':
        purpose = 'Low SOC 이하라 ' if low and source == 'AUTO_CHARGE' else ''
        if detail.get('acknowledged') is True:
            return '충전 시작 요청 수락', purpose + '충전 시작을 요청했습니다. 충전기가 요청을 수락해 실제 전류를 확인합니다.'
        return ('충전 시작 요청 실패', purpose + '충전 시작을 시도했으나 충전기 요청 수락을 확인하지 못했습니다.'
                + _comm_issue(detail))
    if action == 'stop_charge':
        purpose = 'High SOC로 ' if source == 'HIGH_SOC' else ''
        if detail.get('acknowledged') is True:
            return '충전 중단 요청 수락', purpose + '충전 중단을 요청했습니다. 충전기가 요청을 수락해 전류와 DO2를 확인합니다.'
        return ('충전 중단 요청 실패', purpose + '충전 중단을 시도했으나 충전기 요청 수락을 확인하지 못했습니다.'
                + _comm_issue(detail))
    if action in {'automatic_mode', 'manual_mode'} and detail.get('acknowledged') is not True:
        return '충전기 모드 전환 실패', '충전기에 충전 모드 변경을 요청했으나 수락을 확인하지 못했습니다.'
    return None


def _get_status_failure(detail):
    stage = detail.get('response_stage') or detail.get('stage')
    error_type = detail.get('error_type')
    if stage == 'CONNECTING':
        reason = '충전기에 TCP 연결을 맺지 못했습니다.'
        if error_type == 'TimeoutError':
            reason = '충전기 TCP 연결 시간이 초과됐습니다.'
    else:
        reason = {
            'CONNECTED': '충전기에 연결했지만 getStatus를 전송하지 못했습니다.',
            'REQUEST_SENT': 'getStatus를 보냈지만 충전기 응답을 받지 못했습니다.',
            'RESPONSE_HEADER_TIMEOUT': 'getStatus를 보냈지만 응답 헤더 수신 시간이 초과됐습니다.',
            'RESPONSE_DATA_TIMEOUT': '충전기가 응답했지만 응답 본문 수신 시간이 초과됐습니다.',
            'RESPONSE_HEADER_INCOMPLETE': '충전기가 응답 헤더를 끝까지 보내기 전에 연결이 끊겼습니다.',
            'RESPONSE_DATA_INCOMPLETE': '충전기가 응답 본문을 끝까지 보내기 전에 연결이 끊겼습니다.',
            'RESPONSE_HEADER_MISMATCH': '충전기 응답 헤더가 getStatus 요청과 일치하지 않습니다.',
            'RESPONSE_JSON_INVALID': '충전기 응답 본문을 상태 JSON으로 읽을 수 없습니다.',
            'STATUS_INVALID': '충전기는 응답했지만 충전 모드나 전류 등 필수 상태값이 빠져 있습니다.',
            'API_REJECTED': f"충전기가 getStatus를 거절했습니다. 응답 코드 {detail.get('ret_code')}.",
        }.get(stage, '충전기의 현재 상태를 확인하지 못했습니다.')
    address = detail.get('ip')
    error = detail.get('error') or _map(detail.get('reply')).get('err_msg')
    if address:
        reason += f" 연결 대상 {address}:{detail.get('port', 19106)}."
    if error:
        reason += f' {error}'
    return reason


def explain(record):
    """Return a label and reason for the operator timeline, or None for routine telemetry."""
    kind = record.get('kind')
    detail = _map(record.get('detail'))
    context = _map(record.get('context'))
    band = _map(context.get('soc')).get('band')
    low = band == 'LOW' and context.get('auto_enabled') is True
    if kind == 'SOC_READ':
        return 'SOC 조회', detail.get('message') or '현재 배터리 SOC를 조회했습니다.'
    if kind == 'BATTERY_SOC_ALERT':
        level = detail.get('severity')
        return (f'배터리 {level} ({detail.get("threshold")}%)' if level else '저전력 경고 해제',
                detail.get('message') or '배터리 SOC 경고 상태 변경')
    if kind in {'DISCHARGE_ALERT','DISCHARGE_ALERT_CLEARED'}:
        label = '방전 위험 경고 해제' if kind.endswith('CLEARED') else '방전 위험 ' + ('긴급' if detail.get('severity')=='CRITICAL' else '주의')
        return label, detail.get('message') or label
    if kind == 'CHARGER_COMM_RECOVERED':
        return '충전기 통신 복구', detail.get('message') or '최신 충전기 응답 확인'
    if kind == 'CHARGE_LOG_RESUMED':
        return '충전 로그 기록 재개', detail.get('message') or '앞서 중단된 충전 로그가 다시 기록됐습니다.'
    if kind == 'CHARGE_DO2_DROPPED':
        return 'DO2 실출력 꺼짐 감지', detail.get('message') or 'DO2가 ON에서 OFF로 바뀌었습니다.'
    if kind == 'CHARGER_START_FALLBACK':
        return '충전기 START 별도 전송 시도', detail.get('message') or '기존 충전 조건을 다시 확인했습니다.'
    if kind == 'LOW_SOC_CP_RESTART':
        label = 'Low SOC 충전 사이클 IDLE 초기화' if detail.get('state') == 'IDLE' else 'Low SOC 직접 충전 재시작'
        return label, detail.get('message') or label
    if kind == 'ACTIVE_CHARGE':
        label = {'TIMEOUT': 'ACTIVE 충전 확인 시간 초과', 'CHARGE_RECOVERY': '충전 복구',
                 'CHARGER_RECONNECTING': '충전기 통신 재연결'}.get(detail.get('state'), '실제 충전 확인')
        return label, detail.get('message') or label
    if kind == 'DO2_WRITE':
        code = detail.get('ret_code')
        if detail.get('error') or code not in (None, 0):
            state = 'ON' if detail.get('requested') is True else 'OFF'
            return 'DO2 요청 실패', f'DO2 {state} 요청 실패 · ' + str(detail.get('error') or f'응답 코드 {code}')
    if kind == 'CHARGE_START_RESULT':
        state=detail.get('state')
        label={'CONFIRMED':'충전 시작 확인','NOT_CHARGING':'START 후 충전 안 됨','WAIT_FEEDBACK':'START 후 실상태 미확인',
               'TIMEOUT_UNVERIFIED':'START 후 실제 충전 확인 시간 초과',
               'SUPERSEDED_BY_STOP':'START 확인 중 STOP 요청','NOT_SENT':'충전 시작 미전송',
               'REJECTED':'충전 시작 요청 거절'}.get(state,'START 처리 상태')
        return label, str(detail.get('message') or '충전 상태를 확인 중입니다.')
    if kind == 'HIGH_SOC_RECHECK':
        return _stop_recheck(detail, context)
    if kind == 'HIGH_SOC_SIGNAL_REAPPEARED':
        inputs = []
        if detail.get('do_state') is True:
            inputs.append('DO2')
        if detail.get('amr_charging') is True:
            inputs.append('AMR 충전 신호')
        return ('High SOC 종료 뒤 신호 재감지',
                'High SOC로 충전 종료를 확인한 뒤 ' + '와 '.join(inputs)
                + '가 다시 ON으로 확인됐습니다. 실제 전류를 확인하고 충전 중단을 다시 요청합니다.')
    if kind == 'HIGH_SOC_WATCH':
        return _high_watch(detail, context)
    if kind == 'LIVE_CHARGE':
        if detail.get('state') == 'START_NOT_SENT':
            return '충전 시작 미전송', ('Low SOC 이하입니다. ' if low else '') + str(detail.get('message') or '')
        return _live_charge(detail, context, low and record.get('source') == 'AUTO_CHARGE')
    if kind == 'CHARGER_COMM':
        return _charger_comm(record, detail, context, low)
    if kind == 'OFF_REQUEST':
        reason = detail.get('reason')
        if reason == 'HIGH_SOC':
            return 'High SOC 충전 중단 요청', '배터리가 High SOC에 도달해 충전 중단을 요청했습니다.'
        if reason == 'HIGH_SOC_RECHARGE_DETECTED':
            return _stop_recheck({}, context)
        return '충전 중단 요청', detail.get('message') or '충전 중단을 요청했습니다.'
    if kind == 'CP_START_REQUESTED':
        return ('충전 시작 요청 수락', ('Low SOC 이하라 ' if low else '')
                + '현재 충전 위치에서 START를 요청했습니다. DO2 ON 확인과 충전기 요청 수락 후 실제 충전을 확인합니다.')
    if kind == 'DOCK_CHARGE_CONFIRMED':
        return '도킹 충전 확인', '카메라 도킹이 완료됐고 AMR의 충전 신호가 확인됐습니다.'
    if kind in {'DOCK_CHARGE_FAILED', 'AUTO_DOCK_FAILED'}:
        return ('충전 도킹 실패', ('Low SOC 이하라 도킹을 시도했습니다. ' if low else '')
                + '충전 도킹을 완료하지 못했습니다. ' + str(detail.get('message') or detail.get('reason') or ''))
    if kind == 'AUTO_POLICY':
        message = detail.get('message') or ''
        if low:
            if '충전기' in message or '도킹' in message or any(word in message for word in ('충전', '이동', '안전', 'Task', '대기')):
                return 'Low SOC 충전 판단', '배터리가 Low SOC 이하입니다. ' + message
        if band == 'LOW' and context.get('auto_enabled') is False:
            return '자동충전 사용 꺼짐', '배터리가 Low SOC 이하이고 자동충전 사용 설정이 꺼져 있습니다.'
        if band == 'HIGH' and '도킹' in message and ('보류' in message or '완료 후' in message):
            return '충전 중단 대기', 'High SOC에 도달했습니다. 진행 중인 도킹이 끝난 뒤 충전 종료를 확인합니다.'
    return None
