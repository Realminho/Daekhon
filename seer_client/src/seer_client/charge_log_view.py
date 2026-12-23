"""Readable Korean timestamps and spreadsheet export for charge-watch records."""

import csv
from datetime import datetime, timedelta, timezone
import io
import json
import math
from collections.abc import Mapping
from .charge_reason import explain


KST = timezone(timedelta(hours=9), 'KST')
CSV_HEADERS = (
    '기록 시각 (KST)', '충전 결과', '이해하기 쉬운 사유', '이벤트', '실행 경로', '사유 / 메시지', 'SOC (%)', 'Low (%)', 'High (%)',
    'SOC 구간', 'VDA 위치', '자동충전 사용', '충전기 요청', '요청 시각 (KST)', '응답 단계', '응답 코드',
    '응답 수락', '응답 시간 (ms)', 'START 후 경과 (초)', '요청 모드', 'START 요청', 'STOP 요청',
    'DO2 실출력', 'DO2 조회 시각 (KST)', 'AMR 충전 신호', '배터리 전류 (A)', 'AMR 조회 시각 (KST)',
    '충전기 실모드', '충전기 충전 상태', '충전기 신호', '출력 전류 (A)', '출력 전압 (V)',
    '충전기 출력 변화', '충전기 조회 시각 (KST)', '실상태 최신 여부', '도킹 단계',
    'SOC API', 'SOC 경과 (초)', 'SOC 재조회 상태', '물리 EMC', '드라이버 EMC', '소프트 EMC', '충전 확인 대기 (초)',
)


def _epoch(value):
    if type(value) is bool or value is None:
        return None
    try:
        stamp = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return stamp if math.isfinite(stamp) and stamp > 0 else None


def time_kst(value):
    """An explicit KST suffix keeps Excel from hiding seconds or milliseconds."""
    stamp = _epoch(value)
    if stamp is None:
        return ''
    try:
        timestamp = datetime.fromtimestamp(stamp, KST)
    except (ValueError, OSError, OverflowError):
        return ''
    return timestamp.isoformat(sep=' ', timespec='milliseconds').removesuffix('+09:00') + ' KST'


def record_time_key(record):
    return _epoch(record.get('at')) or float('inf')


def recent_events(records, limit=12):
    entries = sorted((record for record in records if isinstance(record, Mapping)),
                     key=lambda record: _epoch(record.get('at')) or -float('inf'))
    return [dict(record, at_kst=time_kst(record.get('at'))) for record in entries[-limit:]]


def recent_reasons(records, limit=12):
    results = []
    seen = set()
    for record in reversed(recent_events(records, limit=40)):
        explanation = explain(record)
        if explanation is None:
            continue
        label, reason = explanation
        key = (label, reason, record.get('source'))
        if key in seen:
            continue
        seen.add(key)
        results.append(dict(record,display_label=label,display_reason=reason))
        if len(results) == limit:
            break
    return list(reversed(results))


def _mapping(value):
    return value if isinstance(value, Mapping) else {}


def _flag(value):
    return 'ON' if value is True else 'OFF' if value is False else ''


def _first(*values):
    return next((value for value in values if value is not None and value != ''), None)


def _safe_cell(value):
    if isinstance(value, str) and value.lstrip().startswith(('=', '+', '-', '@')):
        return "'" + value
    return value


def _row(record, explanation):
    detail = _mapping(record.get('detail'))
    context = _mapping(record.get('context'))
    soc = _mapping(context.get('soc'))
    safety = _mapping(context.get('safety'))
    do2 = _mapping(context.get('do2'))
    amr = _mapping(context.get('amr_charge'))
    charger = _mapping(context.get('charger'))
    physical = _mapping(detail.get('charger_readback') or charger.get('status') or detail.get('status') or detail.get('charger'))
    reply = _mapping(detail.get('reply'))
    reason = ' · '.join(dict.fromkeys(str(value) for value in
        (detail.get('reason'), detail.get('error'), reply.get('err_msg'), detail.get('message')) if value))
    if not reason:
        reason = context.get('decision') or ''
    actual_do2 = _first(do2.get('state'), detail.get('do2'), detail.get('do_state'))
    if record.get('kind') == 'DO2_FEEDBACK':
        actual_do2 = detail.get('state')
    signal = _first(*(physical.get(name) for name in
                      ('charging_signal','is_charging','charging','charging_status')))
    freshness = ' / '.join(
        name + (' 최신' if sample.get('fresh') else ' 이전') for name,sample in
        (('DO2',do2),('AMR',amr),('충전기',charger)) if sample.get('observed_at'))
    mode = _first(charger.get('mode'),detail.get('observed_mode'),
        'MANUAL' if physical.get('is_manual') is True else 'AUTO' if physical.get('is_manual') is False else None)
    label, plain_reason = explanation or ('', '')
    return (
        time_kst(record.get('at')), label, plain_reason, record.get('kind'), record.get('source') or detail.get('request_source'), reason,
        _first(soc.get('value'),record.get('soc')), _first(soc.get('low'),detail.get('low_soc')),
        _first(soc.get('high'),detail.get('high_soc')), soc.get('band'), context.get('vda_point'),
        _flag(context.get('auto_enabled')), detail.get('action'), time_kst(detail.get('request_at')),
        _first(detail.get('response_stage'),detail.get('stage')), detail.get('ret_code'), _flag(detail.get('acknowledged')),
        detail.get('elapsed_ms'), detail.get('start_elapsed_s'), detail.get('requested_mode'), _flag(detail.get('start_requested')),
        _flag(detail.get('stop_requested')), _flag(actual_do2), time_kst(do2.get('observed_at')),
        _flag(_first(amr.get('charging'),detail.get('amr_charging'))), amr.get('current_a'),
        time_kst(amr.get('observed_at')), mode,
        _first(physical.get('charging_mode'),physical.get('equipment_status')),
        _flag(signal) if type(signal) is bool else signal, detail.get('output_current',physical.get('output_current')), physical.get('output_voltage'),
        detail.get('output_transition'), time_kst(charger.get('observed_at')), freshness, context.get('dock_stage'),
        soc.get('api'), soc.get('age_s'), soc.get('query_message'), _flag(safety.get('physical_emergency')),
        _flag(safety.get('driver_emc')), _flag(safety.get('soft_emc')), detail.get('elapsed_s'),
    )


def read_records(lines):
    for line in lines:
        try:
            record = json.loads(line.decode('utf-8-sig', errors='replace'))
        except (ValueError, RecursionError):
            continue
        if isinstance(record, Mapping):
            yield record


def write_csv(stream, records):
    """Write an already ordered sequence of records as Korean Excel CSV."""
    buffer = io.StringIO(newline='')
    writer = csv.writer(buffer)
    has_records = False
    last_routine = None
    wrote_row = False
    for record in records:
        if not has_records:
            stream.write(b'\xef\xbb\xbf')
            writer.writerow(CSV_HEADERS)
            has_records = True
        explanation = explain(record)
        detail = _mapping(record.get('detail'))
        if (explanation is None and record.get('kind') == 'CHARGER_COMM'
                and detail.get('action') == 'getStatus' and detail.get('read_success') is True):
            last_routine = record
            continue
        writer.writerow(tuple(_safe_cell(value) for value in _row(record, explanation)))
        wrote_row = True
        if buffer.tell() >= 64*1024:
            stream.write(buffer.getvalue().encode('utf-8'))
            buffer.seek(0)
            buffer.truncate()
    if not wrote_row and last_routine:
        writer.writerow(tuple(_safe_cell(value) for value in _row(
            last_routine, ('충전기 상태 확인', '충전기 상태를 정상적으로 수신했습니다.'))))
    stream.write(buffer.getvalue().encode('utf-8'))
    return has_records


def csv_export(data):
    """Flatten a JSONL payload into a chronological Korean Excel CSV."""
    stream = io.BytesIO()
    write_csv(stream, sorted(read_records(data.splitlines()), key=record_time_key))
    return stream.getvalue()
