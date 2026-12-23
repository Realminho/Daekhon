"""Timestamped charge decisions, physical feedback and ChargerApp exchanges."""
from collections.abc import Mapping
from contextvars import ContextVar
from functools import wraps
from heapq import merge
import json
import math
import os
import threading
import time
from pathlib import Path
from .charge_log_view import read_records, record_time_key, time_kst, write_csv
from .charge_reason import explain

_scope = ContextVar('charge_trace_scope', default=None)
_exchange_stage = ContextVar('charge_exchange_stage', default=None)
_log_lock = threading.Lock()
FEEDBACK_MAX_AGE_S = 5.
CHARGER_MAX_AGE_S = 25.
START_FEEDBACK_GRACE_S = 5.
START_FEEDBACK_LOG_INTERVAL_S = 15.
DIAGNOSTIC_POLL_S = 8.
ACTIVE_CHARGE_TIMEOUT_S = 15.
_STATUS_FIELDS = (
    'is_manual', 'is_auto', 'charging', 'is_charging', 'charging_status', 'charging_signal',
    'charging_mode', 'equipment_status', 'state_machine', 'output_current', 'output_voltage', 'charging_time',
    'error', 'error_code', 'err_msg', 'alarm', 'alarm_code', 'fault', 'fault_code',
)
_FLAG_FIELDS = ('manual_mode_switching', 'manual_mode', 'start_charging', 'stop_charging', 'is_manual')


def _fields(value, names):
    if not isinstance(value, Mapping):
        return {}
    fields = {}
    for name in names:
        raw = value.get(name)
        if isinstance(raw, str):
            fields[name] = raw[:320]
        elif type(raw) in (bool, int) or type(raw) is float and math.isfinite(raw):
            fields[name] = raw
    return fields


def _mode(is_manual):
    if is_manual is True:
        return 'MANUAL'
    if is_manual is False:
        return 'AUTO'
    return 'UNKNOWN'


def _output_active(physical):
    try:
        current=float(physical.get('output_current'))
    except (TypeError,ValueError):
        return None
    return current>.3 if math.isfinite(current) else None


def trace(source, *, manager=False, policy=False):
    """Carry the Adapter and operation into the existing charger worker thread."""
    def decorate(function):
        @wraps(function)
        async def wrapped(*args, **kwargs):
            subject = args[0] if args else kwargs.get('manager' if manager else 'vehicle', kwargs.get('self'))
            if subject is None:
                return await function(*args, **kwargs)
            vehicle = subject.client if manager else subject
            parent = _scope.get()
            inherited = parent[1] if parent is not None and parent[0] is vehicle else None
            token = _scope.set((vehicle, source or kwargs.get('source') or inherited or function.__name__))
            try:
                return await function(*args, **kwargs)
            finally:
                try:
                    if policy:
                        policy_observation(subject)
                except (AttributeError,TypeError,ValueError) as exc:
                    subject._charge_watch_log_error=str(exc)
                finally:
                    _scope.reset(token)
        return wrapped
    return decorate


def _sample(observation, max_age_s):
    if not observation:
        return dict(fresh=False)
    age = max(0., time.monotonic() - observation['monotonic'])
    return dict({name: value for name, value in observation.items() if name != 'monotonic'},
                age_s=round(age, 2), fresh=age <= max_age_s)


def soc_status(vehicle, manager):
    from .charge_feedback import soc_fresh
    try:
        value = float(vehicle._battery)
    except (AttributeError,TypeError,ValueError):
        value = None
    fresh = soc_fresh(vehicle)
    config = getattr(manager, 'config', None)
    low, high = getattr(config, 'low_soc', None), getattr(config, 'high_soc', None)
    band = 'UNKNOWN'
    if value is not None and fresh and low is not None and high is not None:
        band = 'HIGH' if value >= high else 'LOW' if value <= low else 'BETWEEN'
    stamp = getattr(vehicle, '_battery_last_accepted_at', None)
    age = max(0., time.monotonic() - stamp) if stamp else None
    return dict(value=value if getattr(vehicle,'_battery_known',False) and value is not None and math.isfinite(value) else None,
                fresh=fresh, age_s=round(age, 2) if age is not None else None, low=low, high=high, band=band,
                api=getattr(vehicle,'_battery_last_accepted_api',None),
                last_query_at=getattr(manager,'_soc_feedback_checked_at',None),
                query_message=getattr(manager,'_soc_feedback_error',''))


def snapshot(vehicle, manager):
    config = getattr(manager, 'config', None)
    flight = getattr(vehicle, '_dock_flight_status', {}) or {}
    motor = getattr(vehicle, 'motor_recovery', None)
    cp = getattr(manager, '_cp_location_status', {}) or {}
    do2 = _sample(getattr(manager, '_charge_do_feedback', None), FEEDBACK_MAX_AGE_S)
    amr = _sample(getattr(manager, '_charge_amr_feedback', None), FEEDBACK_MAX_AGE_S)
    charger = _sample(getattr(manager, '_charge_charger_feedback', None), CHARGER_MAX_AGE_S)
    last_attempt = _sample(getattr(manager, '_charge_charger_last_read', None), CHARGER_MAX_AGE_S)
    # The last good value remains visible alongside a failed read, but does
    # not appear as current if the most recent getStatus failed.
    if last_attempt.get('ok') is False:
        charger['fresh'] = False
    last_control = _sample(getattr(manager, '_charge_last_control', None), CHARGER_MAX_AGE_S)
    if last_control.get('request_at', 0.) > charger.get('request_at', 0.):
        charger['before_latest_control'] = True
        charger['fresh'] = False
    connected=getattr(vehicle,'is_connected',None)
    return dict(
        soc=soc_status(vehicle, manager), auto_enabled=getattr(config, 'enabled', None),
        controller_online=connected() if callable(connected) else None,
        configured_cp=getattr(config, 'charge_cp', None), vda_point=cp.get('vda_point'),
        vda_age_s=cp.get('vda_age_s'), vda_driving=cp.get('vda_driving'), cp_location_source=cp.get('source'),
        at_cp=cp.get('at_charge_cp'), task_status=getattr(vehicle, '_task_status', None),
        controller_target=getattr(vehicle, '_target_id', None),
        do2=do2, amr_charge=amr, charger=charger, charger_last_read=last_attempt, charger_last_control=last_control,
        dock_session=flight.get('session'), dock_source=flight.get('source'), dock_state=flight.get('state'),
        dock_stage=(getattr(vehicle, '_dock_charge_status', {}) or {}).get('stage'),
        decision=getattr(manager,'decision_reason',None),
        auto_cycle_active=bool(getattr(manager,'auto_cycle_active',False)),
        dock_fault_latched=bool(getattr(manager,'_dock_charge_fault_latched',False)),
        high_soc_latched=bool(getattr(manager,'_high_soc_stop_latched',False)),
        motor_recovery=bool(getattr(motor, 'active', False)),
        safety=dict(blocked=getattr(vehicle, '_blocked', None), physical_emergency=getattr(vehicle, '_physical_emergency', None),
                    driver_emc=getattr(vehicle, '_driver_emergency', None), soft_emc=getattr(vehicle, '_soft_emergency', None),
                    motor_fault=getattr(vehicle, '_motor_fault_present', None)),
        departure=bool(getattr(manager, '_external_departure_override', False) or getattr(manager, '_charger_cp_departure_requested', False)),
        operator_stop=bool(getattr(manager, '_operator_charge_stop', False) or getattr(vehicle, '_mode3_output_stop_requested', False)),
    )


def record(vehicle,kind,detail):
    manager=getattr(vehicle,'auto_charge',None)
    if manager is None:return
    try:
        context=snapshot(vehicle,manager)
        scope=_scope.get()
        with _log_lock:
            at = time.time()
            event = dict(at=at, at_kst=time_kst(at), kind=kind, soc=context['soc']['value'], detail=detail, context=context)
            if scope is not None and scope[0] is vehicle:
                event['source'] = scope[1]
            if kind == 'DO2_WRITE' and detail.get('outcome') != 'IGNORED':
                manager._charge_do_last_write = dict(detail, at=at, source=event.get('source'))
            name=os.environ.get('SEER_STATUS_CACHE_PATH','')
            _record_visible(manager, event)
            if not name:return
            from .charge_log_health import LOG_GAP_S, last_log_event
            previous = getattr(manager, '_charge_watch_last_write_at', None)
            if previous is None:
                last = last_log_event(name) or {}
                previous = last.get('at')
            gap_event = None
            if previous is not None and at - previous >= LOG_GAP_S:
                seconds = round(at - previous, 3)
                gap = dict(last_record_at=previous, resumed_at=at, elapsed_s=seconds,
                    message=f'충전 로그 기록 재개 · 마지막 기록 {time_kst(previous)} · 공백 {seconds:g}초')
                gap_event = dict(event, kind='CHARGE_LOG_RESUMED', detail=gap)
            records = (gap_event, event) if gap_event else (event,)
            data = ''.join(json.dumps(entry, ensure_ascii=False, default=str, allow_nan=False)+'\n'
                           for entry in records).encode('utf-8')
            day = event['at_kst'][:10]
            path=Path(name).with_name(f'charge-watch.{day}.jsonl')
            path.parent.mkdir(parents=True,exist_ok=True)
            with path.open('a+b') as stream:
                if stream.tell():
                    stream.seek(-1, os.SEEK_END)
                    if stream.read(1) != b'\n':
                        stream.write(b'\n')  # Isolate an interrupted write without removing its bytes.
                stream.write(data)
            if gap_event:
                manager._charge_watch_last_gap = gap_event['detail']
                _record_visible(manager, gap_event)
            manager._charge_watch_last_write_at = at
            manager._charge_watch_log_path=str(path)
            manager._charge_watch_log_error=''
    except (OSError,TypeError,ValueError) as exc:manager._charge_watch_log_error=str(exc)


def _record_visible(manager, event):
    manager._charge_watch_events = (*getattr(manager, '_charge_watch_events', ())[-39:], event)
    explanation = explain(event)
    if not explanation:
        return
    label, reason = explanation
    key = (event['kind'], label, event.get('source'))
    seen = getattr(manager, '_charge_summary_seen', {})
    previous = seen.get(key)
    if previous is None or previous[0] != reason or event['at'] - previous[1] >= 120.:
        seen[key] = (reason, event['at'])
        manager._charge_summary_seen = seen
        manager._charge_summary_events = (*getattr(manager, '_charge_summary_events', ())[-39:], event)


def supervise_log_and_soc(manager):
    from .charge_log_health import HEARTBEAT_S

    vehicle = manager.client
    now = time.monotonic()
    soc = soc_status(vehicle, manager)
    if soc['fresh'] and vehicle.is_connected():
        value = soc['value']
        previous = (getattr(manager, '_charge_soc_warning', {}) or {}).get('threshold')
        threshold = next((limit for limit in (10, 20, 30) if value <= limit), None)
        if previous is not None and value <= previous + 2 and (threshold is None or threshold > previous):
            threshold = previous
        level = {10: '긴급', 20: '경고', 30: '주의'}.get(threshold)
        if level:
            label = f'배터리 {level} · SOC {value:g}% · {threshold}% 경고 단계'
        else:
            label = f'SOC {value:g}% · 저전력 경고 해제'
        warning = dict(threshold=threshold, severity=level, soc=value, message=label)
        manager._charge_soc_warning = warning
        if previous != threshold:
            record(vehicle, 'BATTERY_SOC_ALERT', warning)
    from .discharge_supervision import supervise
    supervise(manager, soc, now)
    if now >= getattr(manager, '_charge_supervision_at', 0.):
        manager._charge_supervision_at = now + HEARTBEAT_S
        record(vehicle, 'CHARGE_LOG_HEARTBEAT', dict(message='자동충전 감시 동작 확인'))


def _status_time(**details):
    return dict(observed_at=time.time(), monotonic=time.monotonic(), **details)


def note_do2(vehicle, payload, *, api, error=None):
    manager = getattr(vehicle, 'auto_charge', None)
    if manager is None:
        return
    payload = payload if isinstance(payload, Mapping) else {}
    charge_do = getattr(getattr(manager, 'config', None), 'charge_do', 2)
    values = payload.get('DO', payload.get('do'))
    values = values if isinstance(values, list) else []
    channels = [item for i,item in enumerate(values)
        if str(item.get('id',i) if isinstance(item,Mapping) else i) == str(charge_do)]
    channel = channels[0] if len(channels) == 1 else None
    raw = channel.get('status') if isinstance(channel,Mapping) else channel
    valid = not isinstance(channel,Mapping) or str(channel.get('valid',True)).lower() in ('true','1')
    ok = not error and payload.get('ret_code',0) in (0,None) and valid and len(channels)==1
    normalized = str(raw).strip().lower()
    state = normalized in ('true','1') if ok and normalized in ('true','1','false','0') else None
    feedback = _status_time(state=state, channel=charge_do, api=api, ret_code=payload.get('ret_code'),
                            error=str(error or payload.get('err_msg') or '')[:320])
    previous = getattr(manager,'_charge_do_feedback',{}) or {}
    manager._charge_do_feedback = feedback
    if state is True and not getattr(manager, '_charge_do_on_since', None):
        manager._charge_do_on_since = feedback['observed_at']
    if state is False and getattr(manager, '_charge_do_on_since', None):
        since = manager._charge_do_on_since
        manager._charge_do_on_since = None
        last_write = getattr(manager, '_charge_do_last_write', {}) or {}
        since_write = round(feedback['observed_at'] - last_write['at'], 3) if last_write else None
        recent_off = last_write.get('requested') is False and since_write is not None and 0. <= since_write <= 5.
        if not recent_off and (getattr(manager, '_auto_cycle_active', False)
                or getattr(manager, '_dock_charge_verified', False)):
            held = round(feedback['observed_at'] - since, 3)
            record(vehicle, 'CHARGE_DO2_DROPPED', dict(do2=False, api=api,
                on_duration_s=held, last_local_write=last_write, since_local_write_s=since_write,
                message=f'DO2 실출력 OFF · 직전 ON 관측 후 {held:g}초 · 직전 5초간 Adapter OFF 기록 없음'))
    if (state,feedback['ret_code'],feedback['error']) != (previous.get('state'),previous.get('ret_code'),previous.get('error')):
        record(vehicle,'DO2_FEEDBACK',dict(state=state,api=api,ret_code=feedback['ret_code'],error=feedback['error']))


def note_amr(vehicle, payload, *, api):
    manager = getattr(vehicle, 'auto_charge', None)
    if manager is None:
        return
    from .charge_feedback import charging_value
    values = _fields(payload, ('current','voltage','ret_code','err_msg'))
    accepted = payload.get('ret_code',0) in (0,None)
    charging = charging_value(payload.get('charging',payload.get('charging_status'))) if accepted else None
    previous = getattr(manager,'_charge_amr_feedback',{}) or {}
    manager._charge_amr_feedback = _status_time(
        charging=charging, current_a=values.get('current') if accepted else None,
        voltage_v=values.get('voltage') if accepted else None, api=api, ret_code=values.get('ret_code'))
    if charging is not previous.get('charging'):
        record(vehicle,'AMR_CHARGE_FEEDBACK',dict(charging=charging,api=api))


def exchange_stage(stage, *, payload=None):
    progress = _exchange_stage.get()
    if progress is not None:
        progress['stage'] = stage
        if payload is not None:
            progress['request_flags']=_fields(payload.get('request'),_FLAG_FIELDS)


def charger_exchange(operation):
    """Instrument real ChargerApp TCP calls without adding control requests."""
    def decorate(function):
        @wraps(function)
        def wrapped(charger_ip,*args,**kwargs):
            ctx = _scope.get()
            if ctx is None or getattr(ctx[0], 'auto_charge', None) is None:
                return function(charger_ip,*args,**kwargs)
            vehicle, source = ctx
            progress = {'stage':'PREPARE'}
            token = _exchange_stage.set(progress)
            started = time.time()
            mono = time.monotonic()
            action = 'getStatus' if operation=='read' else args[0] if args else kwargs.get('action')
            detail=dict(action=action, ip=charger_ip, port=kwargs.get('port',19106), api=kwargs.get('message_type',1001),
                        request_at=started, operation=operation)
            result = None
            try:
                result = function(charger_ip,*args,**kwargs)
                return result
            except Exception as exc:
                detail.update(error=str(exc)[:320] or type(exc).__name__, error_type=type(exc).__name__)
                raise
            finally:
                try:
                    manager = vehicle.auto_charge
                    skip_log = False
                    detail.update(stage=progress['stage'], request_flags=progress.get('request_flags',{}),
                                  elapsed_ms=round((time.monotonic()-mono)*1000,1))
                    if operation=='control':
                        flags=detail['request_flags']
                        detail.update(requested_mode=_mode(flags.get('manual_mode_switching')),
                            start_requested=flags.get('start_charging'),stop_requested=flags.get('stop_charging'))
                    if isinstance(result,Mapping):
                        raw=result.get('response_json') or {}
                        detail.update(_fields(result, ('response_stage','ret_code','acknowledged','read_success',
                                                       'tcp_connected_ms','request_sent_ms','response_bytes','protocol_recognized')))
                        detail['reply']=_fields(raw,('ret_code','err_msg','error','message'))
                        detail['message']=str(result.get('message',result.get('detail','')))[:320]
                    if operation=='read':
                        ok=isinstance(result,Mapping) and result.get('read_success') is True
                        previous_read=getattr(manager,'_charge_charger_last_read',{}) or {}
                        physical=_fields(result.get('status'),_STATUS_FIELDS) if ok else {}
                        initial=_fields(raw.get('init_status'),_FLAG_FIELDS) if ok and isinstance(raw,Mapping) else {}
                        detail.update(status=physical, init_status=initial,
                            connect_timeout_s=kwargs.get('connect_timeout_s',2.),
                            response_timeout_s=kwargs.get('response_timeout_s',6.), total_timeout_s=kwargs.get('total_timeout_s'))
                        if ok and previous_read.get('ok') is False:
                            detail['read_recovered']=True
                        explanation=explain(dict(kind='CHARGER_COMM',detail=detail)) if not ok else None
                        manager._charge_charger_last_read=_status_time(ok=ok,stage=detail.get('response_stage',progress['stage']),
                            ret_code=detail.get('ret_code'),error=explanation[1] if explanation else '',source=source)
                        if ok:
                            previous=getattr(manager,'_charge_charger_feedback',{}) or {}
                            before=_output_active(previous.get('status',{}))
                            output=_output_active(physical)
                            mode=_mode(physical.get('is_manual'))
                            detail.update(observed_mode=mode,output_active=output)
                            if (before is None and output is True):
                                detail['output_transition']='OUTPUT_PRESENT'
                            elif before is not None and output is not None and before!=output:
                                detail['output_transition']='OUTPUT_STARTED' if output else 'OUTPUT_STOPPED'
                            manager._charge_charger_feedback=_status_time(status=physical,init_status=initial,
                                mode=mode,output_active=output,source=source,request_at=started,charger_ip=charger_ip)
                            signature=(source,physical,initial)
                            now=time.monotonic()
                            if (not detail.get('read_recovered') and signature==getattr(manager,'_charge_status_signature',None)
                                    and now<getattr(manager,'_charge_status_log_at',0.)):
                                skip_log = True
                            else:
                                manager._charge_status_signature=signature
                                manager._charge_status_log_at=now+30.
                    elif progress['stage'] in ('REQUEST_SENT','REPLY_RECEIVED'):
                        manager._charge_last_control = _status_time(action=action,source=source,request_at=started,
                            requested_mode=detail['requested_mode'],start_requested=detail.get('start_requested'),
                            stop_requested=detail.get('stop_requested'),
                            acknowledged=detail.get('acknowledged'),ret_code=detail.get('ret_code'))
                    if not skip_log:
                        record(vehicle,'CHARGER_COMM',detail)
                    if operation=='control':
                        note_start_exchange(manager,detail,source,mono)
                except (AttributeError, OSError, TypeError, ValueError) as exc:
                    manager=getattr(vehicle,'auto_charge',None)
                    if manager is not None:manager._charge_watch_log_error=str(exc)
                finally:
                    _exchange_stage.reset(token)
        return wrapped
    return decorate


def note_start_exchange(manager, detail, source, request_mono):
    action = detail.get('action')
    sent = detail.get('stage') in ('REQUEST_SENT','REPLY_RECEIVED')
    attempt = getattr(manager,'_charge_start_attempt',None)
    if action=='stop_charge' and sent and attempt is not None:
        manager._charge_start_attempt = None
        if not attempt.get('verified'):
            result=dict(state='SUPERSEDED_BY_STOP',
                message='충전 확인 전에 STOP 요청이 전송되어 이 START 확인을 종료했습니다',
                request_at=attempt['request_at'],request_source=attempt['source'])
            manager._charge_start_result=result
            record(manager.client,'CHARGE_START_RESULT',result)
        return
    if action!='start_charge':
        return
    ack, code = detail.get('acknowledged'), detail.get('ret_code')
    if not sent or (ack is not True and code not in (None,0,'0')):
        message = '충전기에 START를 전송하지 못했습니다' if not sent else f'충전기가 START를 거절했습니다 · 응답 코드 {code}'
        if detail.get('error'):
            message += ' · '+detail['error']
        result=dict(state='NOT_SENT' if not sent else 'REJECTED',message=message,
            request_at=detail['request_at'],request_source=source,ret_code=code)
        manager._charge_start_result=result
        record(manager.client,'CHARGE_START_RESULT',result)
        return
    manager._charge_start_attempt = dict(request_at=detail['request_at'], request_mono=request_mono, source=source,
        acknowledged=ack, ret_code=code)
    manager._charge_start_result=dict(state='REQUESTED',message='START 전송 후 실제 충전 확인 중',
        request_at=detail['request_at'],request_source=source,acknowledged=ack)


def check_start_feedback(manager):
    """Follow a START request through fresh current, AMR charging and DO2 confirmation."""
    attempt=getattr(manager,'_charge_start_attempt',None)
    if attempt is None or attempt.get('verified'):
        return
    context=snapshot(manager.client,manager)
    since=attempt['request_at']
    def from_attempt(name):
        value=context[name]
        return value if value.get('fresh') and value.get('observed_at',0.)>=since else {}
    do2=from_attempt('do2').get('state')
    amr=from_attempt('amr_charge').get('charging')
    charger=from_attempt('charger')
    output=charger.get('output_active')
    current=charger.get('status',{}).get('output_current')
    now=time.monotonic()
    elapsed=max(0.,now-attempt['request_mono'])
    ack=attempt.get('acknowledged')
    ack_text='충전기가 START를 수락했습니다.' if ack is True else 'START 요청을 보냈고 수락 응답을 확인하지 못했습니다.'
    if do2 is True and amr is True and output is True:
        state='CONFIRMED'
        message=f'실제 충전 확인 · DO2 ON, AMR 충전 신호 ON, 충전기 출력 {current} A'
    elif elapsed<START_FEEDBACK_GRACE_S:
        return
    else:
        known=[]
        missing=[]
        if do2 is False:known.append('DO2 실출력 OFF')
        if amr is False:known.append('AMR 충전 신호 OFF')
        if output is False:known.append(f'충전기 출력 {current} A')
        if do2 is None:missing.append('DO2 실출력')
        if amr is None:missing.append('AMR 충전 신호')
        if output is None:missing.append('충전기 출력')
        if known and not getattr(manager.client,'_dock_charge_in_progress',False):
            state='NOT_CHARGING'
            message=ack_text+' 충전 시작 미확인 · '+', '.join(known)
        else:
            timed_out = elapsed >= ACTIVE_CHARGE_TIMEOUT_S
            state = 'TIMEOUT_UNVERIFIED' if timed_out else 'WAIT_FEEDBACK'
            message = ack_text + (' 실제 충전 확인 시간 초과 · 충전 복구 상태 확인' if timed_out else ' 실제 충전 확인 대기')
            if known:message+=' · '+', '.join(known)
        if missing:message+=' · 최신 '+', '.join(missing)+' 미확인'
    key=(state,do2,amr,output)
    if key==attempt.get('last_key') and now<attempt.get('next_log_at',0.):
        return
    if attempt is not getattr(manager,'_charge_start_attempt',None):
        return
    attempt.update(last_key=key,next_log_at=now+START_FEEDBACK_LOG_INTERVAL_S,verified=state=='CONFIRMED')
    detail=dict(state=state,message=message,request_at=since,request_source=attempt['source'],
        acknowledged=ack,ret_code=attempt.get('ret_code'),start_elapsed_s=round(elapsed,2),
        do2=do2,amr_charging=amr,output_current=current)
    manager._charge_start_result=detail
    record(manager.client,'CHARGE_START_RESULT',detail)


def check_active_charge(manager):
    """Explain a sustained ACTIVE cycle without verified current, even before START."""
    from .dock_coordination import update_cp_charge_phase
    context = snapshot(manager.client, manager)
    if (not context['auto_enabled'] or not context['auto_cycle_active']
            or context['departure'] or context['operator_stop']
            or context['high_soc_latched'] or context['soc']['band'] == 'HIGH'):
        manager._active_charge_wait = None
        manager._active_charge_feedback = {}
        if (context['departure'] or context['operator_stop'] or context['high_soc_latched']
                or context['soc']['band'] == 'HIGH'):
            update_cp_charge_phase(manager.client, 'CHARGE_ENDED', 'High SOC·출발·사용자 정지 조건으로 충전 종료')
        return
    do2 = context['do2'].get('state') if context['do2'].get('fresh') else None
    amr = context['amr_charge'].get('charging') if context['amr_charge'].get('fresh') else None
    charger = context['charger'] if context['charger'].get('fresh') else {}
    output = charger.get('output_active')
    current = charger.get('status', {}).get('output_current')
    if do2 is True and amr is True and output is True:
        from .low_soc_cp_retry import cancel as clear_low_soc_retry
        clear_low_soc_retry(manager)
        previous = getattr(manager, '_active_charge_feedback', {})
        report = dict(state='CONFIRMED', message=f'실제 충전 확인 · DO2 ON · AMR 충전 신호 ON · 충전기 {current} A')
        manager._active_charge_wait = None
        manager._active_charge_feedback = report
        update_cp_charge_phase(manager.client, 'CHARGING_CONFIRMED', report['message'])
        if previous.get('state') in {'TIMEOUT', 'CHARGE_RECOVERY', 'CHARGER_RECONNECTING'}:
            record(manager.client, 'ACTIVE_CHARGE', report)
        return
    now = time.monotonic()
    waiting = getattr(manager, '_active_charge_wait', None)
    if waiting is None:
        waiting = manager._active_charge_wait = dict(since=now, since_at=time.time())
    elapsed = now - waiting['since']
    if elapsed < ACTIVE_CHARGE_TIMEOUT_S:
        manager._active_charge_feedback = dict(state='WAITING', message='ACTIVE · 실제 충전 확인 대기', elapsed_s=round(elapsed, 1))
        return

    reasons = []
    if context['controller_online'] is False:
        reasons.append('AMR 연결 끊김')
    if not context['soc']['fresh']:
        reasons.append('최신 SOC 미수신')
    if context['decision']:
        reasons.append(context['decision'])
    last_start = getattr(manager, '_charge_start_result', {})
    if last_start.get('request_at', 0.) >= waiting['since_at'] and last_start.get('message'):
        reasons.append(last_start['message'])
    reasons.append('DO2 ON' if do2 is True else 'DO2 실출력 OFF' if do2 is False else '최신 DO2 실출력 미확인')
    reasons.append('AMR 충전 신호 ON' if amr is True else 'AMR 충전 신호 OFF' if amr is False else '최신 AMR 충전 신호 미확인')
    if current is not None:
        reasons.append(f"충전기 {charger.get('mode', '모드 미확인')} · 출력 {current} A")
    else:
        error = context['charger_last_read'].get('error')
        reasons.append('최신 충전기 출력 미확인' + (f' · {error}' if error else ''))
    comm_failed = (context['charger_last_read'].get('ok') is False
                   or (getattr(manager, '_charge_keep_diagnostic', {}) or {}).get('state') == 'WAIT_CHARGER_STATUS')
    state = 'CHARGER_RECONNECTING' if comm_failed else 'TIMEOUT'
    label = '충전기 통신 장애 · 재연결 시도 중' if comm_failed else '실제 충전 확인 시간 초과 · 충전 복구 확인 중'
    report = dict(state=state, phase='CHARGER_RECONNECTING' if comm_failed else 'CHARGE_RECOVERY',
                  message=label+' · '+' · '.join(reasons),
                  elapsed_s=round(elapsed, 1), do2=do2, amr_charging=amr, output_current=current)
    manager._active_charge_feedback = report
    update_cp_charge_phase(manager.client, report['phase'], report['message'])
    if report['message'] != waiting.get('message') or now >= waiting.get('next_log_at', 0.):
        waiting.update(message=report['message'], next_log_at=now+30.)
        record(manager.client, 'ACTIVE_CHARGE', report)


def diagnostic_status(manager):
    if manager is None:
        return {}
    charger = _sample(getattr(manager,'_charge_charger_feedback',None),CHARGER_MAX_AGE_S)
    last_read = _sample(getattr(manager,'_charge_charger_last_read',None),CHARGER_MAX_AGE_S)
    if last_read.get('ok') is False:
        charger['fresh']=False
    last_control=getattr(manager,'_charge_last_control',{}) or {}
    if last_control.get('request_at',0.)>charger.get('request_at',0.):
        charger['fresh']=False
    return dict(charger=charger,charger_read=last_read,
        do2=_sample(getattr(manager,'_charge_do_feedback',None),FEEDBACK_MAX_AGE_S),
        amr=_sample(getattr(manager,'_charge_amr_feedback',None),FEEDBACK_MAX_AGE_S),
        last_start=dict(getattr(manager,'_charge_start_result',{}) or {}),
        active_charge=dict(getattr(manager,'_active_charge_feedback',{}) or {}))


def policy_observation(manager):
    """Keep the final decision when SOC/safety changes even without a wire request."""
    c=manager.client
    context=snapshot(c,manager)
    reason=manager.decision_reason
    signature=(reason,context['soc']['band'],context['auto_enabled'],context['controller_online'],
               context['at_cp'],context['departure'],context['operator_stop'],
               context['motor_recovery'], tuple(context['safety'].values()))
    now=time.monotonic()
    last=getattr(manager,'_charge_policy_log_key',None)
    if last==signature and now<getattr(manager,'_charge_policy_next',0.):
        return
    if last is not None and last[1:]==signature[1:] and now<getattr(manager,'_charge_policy_throttle',0.):
        return
    manager._charge_policy_log_key=signature
    manager._charge_policy_next=now+60.
    manager._charge_policy_throttle=now+3.
    record(c,'AUTO_POLICY',dict(message=reason, dock_retry_pending=bool(getattr(manager,'_dock_charge_retry_at',0.)>now),
        dock_latched_error=getattr(manager,'_dock_charge_last_error',''),
        last_off_reason=(getattr(manager,'last_charge_off',{}) or {}).get('reason')))


@trace('READ_ONLY_DIAGNOSTIC', manager=True)
async def observe_waiting(manager):
    """Poll configured charger readback by default, including with SOC control off."""
    import asyncio
    from .operator_charge_start import work_active
    vehicle=manager.client
    if not manager.config.charger_ip or work_active(vehicle) or getattr(getattr(vehicle,'motor_recovery',None),'active',False):
        return
    context=snapshot(vehicle,manager)
    if context['departure']:
        return
    now=time.monotonic()
    if now<getattr(manager,'_charge_diagnostic_at',0.):
        return
    attempt=getattr(manager,'_charge_start_attempt',None)
    waiting=attempt is not None and not attempt.get('verified')
    interval=2. if waiting else 3. if context['auto_cycle_active'] else DIAGNOSTIC_POLL_S
    manager._charge_diagnostic_at=now+interval
    if vehicle.is_connected() and (not context['do2']['fresh'] or context['do2'].get('state') is None):
        query=getattr(getattr(vehicle,'io',None),'query',None)
        if callable(query):
            try:
                await asyncio.wait_for(query(),timeout=1.)
            except Exception as exc:
                note_do2(vehicle,{},api=1013,error=str(exc) or type(exc).__name__)
    if vehicle.is_connected() and (not context['amr_charge']['fresh'] or context['amr_charge'].get('charging') is None):
        getter=getattr(getattr(vehicle,'status_service',None),'get_battery',None)
        if callable(getter):
            try:
                await asyncio.wait_for(getter(),timeout=1.)
            except Exception:
                pass  # Sample age and missing AMR feedback are shown by check_start_feedback.
    if (not manager.config.charger_ip or (context['charger']['fresh'] and context['charger']['age_s']<3.)
            or now < getattr(manager, '_charge_keep_charger_read_at', 0.)
            or work_active(vehicle) or getattr(manager,'_external_departure_override',False)
            or getattr(manager,'_charger_cp_departure_requested',False)):
        return
    from .webui import _SEER_CHARGER_TX_LOCK
    if not _SEER_CHARGER_TX_LOCK.acquire(False):
        return
    try:
        from .charger_app_manual import read_charger_app_status
        from .mode3_charger import _wire_call
        result = await _wire_call(read_charger_app_status,manager.config.charger_ip,
            connect_timeout_s=.4,response_timeout_s=.6,total_timeout_s=1.)
        ok = isinstance(result, Mapping) and result.get('read_success') is True
    except (OSError,EOFError,RuntimeError,ValueError):
        ok = False  # The exchange already records stage and exception.
    finally:
        _SEER_CHARGER_TX_LOCK.release()
    if ok:
        manager._charge_diagnostic_failure_delay = 0.
    else:
        delay = min(30., max(5., 2 * getattr(manager, '_charge_diagnostic_failure_delay', 0.)))
        manager._charge_diagnostic_failure_delay = delay
        manager._charge_diagnostic_at = time.monotonic() + delay


def observation(manager,report):
    key=(report.get('state'),report.get('restart_count'),report.get('message'))
    now=time.monotonic()
    if key==getattr(manager,'_charge_watch_last',None) and now<getattr(manager,'_charge_watch_next',0.):return
    manager._charge_watch_last=key
    manager._charge_watch_next=now+60.
    record(manager.client,'LIVE_CHARGE',dict(report))


def _log_paths(status_path):
    if status_path is None:
        return (), ()
    folder = Path(status_path).parent
    legacy = (folder/'charge-watch.previous.jsonl', folder/'charge-watch.jsonl')
    dated = tuple(sorted(folder.glob('charge-watch.[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9].jsonl')))
    return legacy, dated


def _complete_lines(paths):
    for path in paths:
        try:
            with path.open('rb') as stream:
                for line in stream:
                    if line.endswith(b'\n'):
                        yield line
        except FileNotFoundError:
            continue


def _fallback_lines(recent):
    for event in recent:
        if isinstance(event, dict):
            yield (json.dumps(event, ensure_ascii=False, default=str)+'\n').encode('utf-8')


def write_download(stream, status_path, recent=(), *, as_csv=False):
    """Export date archives and v59 logs without loading the full history."""
    legacy, dated = _log_paths(status_path)
    if not as_csv:
        for line in _complete_lines((*legacy, *dated)):
            stream.write(line)
        if not stream.tell():
            for line in _fallback_lines(recent):
                stream.write(line)
        return 'OK' if stream.tell() else 'EMPTY'

    has_data = False

    def collect(paths):
        nonlocal has_data

        def tracked_lines():
            nonlocal has_data
            for line in _complete_lines(paths):
                has_data = True
                yield line

        return sorted(read_records(tracked_lines()), key=record_time_key)

    old_records = collect(legacy)
    daily_records = (record for path in dated for record in collect((path,)))
    if write_csv(stream, merge(old_records, daily_records, key=record_time_key)):
        return 'OK'
    if has_data:
        return 'INVALID'
    records = sorted(read_records(_fallback_lines(recent)), key=record_time_key)
    return 'OK' if write_csv(stream, records) else 'EMPTY'


def download(status_path, recent=()):
    """Return the raw export for callers that need bytes."""
    from io import BytesIO

    stream = BytesIO()
    write_download(stream, status_path, recent)
    return stream.getvalue()
