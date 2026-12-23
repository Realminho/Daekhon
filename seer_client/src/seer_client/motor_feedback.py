"""Strict per-motor API1040 feedback from the supplied Robokit API reference."""
import math
from collections.abc import Mapping


def read_motors(payload, names):
    rows = payload.get('motor_info') if isinstance(payload, Mapping) else None
    if not isinstance(rows, list):
        raise ValueError('API1040 motor_info 미수신 · 드라이버 정지 원인 확인 필요')
    found = {}
    for row in rows:
        if not isinstance(row, Mapping):
            raise ValueError('API1040 motor_info 형식 오류')
        name = row.get('motor_name')
        if name not in names:
            raise ValueError(f'API1040 요청 밖 모터 {name}')
        if name in found or type(row.get('emc')) is not bool:
            raise ValueError(f'API1040 {name} emc 실상태 미확인')
        code = row.get('error_code')
        if code is not None and (type(code) is not int or code < 0):
            raise ValueError(f'API1040 {name} error_code 미확인')
        err = row.get('err')
        if type(err) is int and err in (0,1): err = bool(err)
        if type(err) is not bool and code is None:
            raise ValueError(f'API1040 {name} 오류 상태 미수신')
        if 'speed' in row:
            speed = float(row['speed'])
            if not math.isfinite(speed) or abs(speed) > .005:
                raise ValueError(f'API1040 {name} 실제 모터 정지 미확인: {row["speed"]}')
        found[name] = dict(row, err=bool(err or code), error_code=code)
    if set(found) != set(names):
        raise ValueError('API1040 모터 누락: '+', '.join(sorted(set(names)-set(found))))
    return found


def fault_scope(rows, owned):
    """Include a fault present only in API1040, without widening the scope."""
    faulted = []
    for name,row in rows.items():
        if (row['emc'] or row['err']) and name not in owned:
            raise ValueError(f'API1040 복구 대상 밖 {name} 드라이버 정지/오류 · 활성화 보류')
        if row['err'] and row['error_code'] not in (0x2000,):
            raise ValueError(f'API1040 {name} 다른 드라이버 오류 {row["error_code"]} · 활성화 보류')
        if row['err']:
            faulted.append(name)
    return tuple(faulted)


def reset_scope(rows, owned):
    """Driver-stop recovery applies only to this incident's named motors."""
    fault_scope(rows, owned)
    stopped = [name for name,row in rows.items() if row['emc']]
    if not stopped:
        raise ValueError('driver_emc=True이나 API1040의 대상 모터 EMC 확인 불일치')
    return tuple(stopped)


def healthy(rows):
    return all(not row['emc'] and not row['err'] and row['error_code'] in (None,0)
               for row in rows.values())
