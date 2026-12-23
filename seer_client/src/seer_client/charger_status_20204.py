"""Read-only charger status via legacy charger TCP 20204, API 1001.

Distinct from AMR BMS API 19204; values are charger-reported only.
No control action is sent. Device compatibility requires field verification.
"""
from __future__ import annotations
import ipaddress
import json
import socket
import struct
from typing import Any

_HEADER = struct.Struct('!BBHIH6s')
_MAX_REPLY = 1024 * 1024


def _exact(sock: socket.socket, count: int) -> bytes:
    chunks = []
    while count:
        data = sock.recv(count)
        if not data:
            raise ConnectionError('충전기 연결이 응답 도중 종료됨')
        chunks.append(data)
        count -= len(data)
    return b''.join(chunks)


def read_charger_status(ip: str, *, port: int = 20204, timeout: float = 3.0) -> dict[str, Any]:
    """Query charger-reported status; never infer AMR SOC or approve robot motion."""
    ip = str(ip or '').strip()
    try:
        ipaddress.IPv4Address(ip)
    except ipaddress.AddressValueError as exc:
        raise ValueError('충전기 IPv4 주소를 먼저 등록하세요') from exc
    payload = json.dumps({'simple': False}, separators=(',', ':')).encode('utf-8')
    packet = _HEADER.pack(0x5A, 1, 1, len(payload), 1001, b'\x00' * 6) + payload
    with socket.create_connection((ip, int(port)), timeout=timeout) as sock:
        sock.settimeout(timeout)
        sock.sendall(packet)
        sync, version, seq, size, message_type, _reserved = _HEADER.unpack(_exact(sock, 16))
        if sync != 0x5A or version not in (1, 2) or seq != 1 or message_type != 11001:
            raise ValueError(f'20204 충전기 응답 헤더 불일치: sync={sync} version={version} seq={seq} type={message_type}')
        if not 1 <= size <= _MAX_REPLY:
            raise ValueError(f'20204 충전기 응답 길이 오류: {size}')
        try:
            raw = json.loads(_exact(sock, size).decode('utf-8'))
        except (UnicodeError, json.JSONDecodeError) as exc:
            raise ValueError('20204 충전기 JSON 응답 해석 실패') from exc
    if not isinstance(raw, dict):
        raise ValueError('20204 충전기 상태 응답이 JSON 객체가 아님')
    ret_code = raw.get('ret_code', 0)
    if ret_code not in (0, None):
        raise ValueError(f'20204 충전기 상태 API 오류: ret_code={ret_code}')
    state = raw.get('status', {})
    output = raw.get('output', {})
    alarms = raw.get('alarms', {})
    if not isinstance(state, dict): state = {}
    if not isinstance(output, dict): output = {}
    if not isinstance(alarms, dict): alarms = {}
    return {
        'charger_ip': ip, 'port': int(port), 'protocol': 'charger_tcp_16byte',
        'verified_transport': True, 'mode_manual': state.get('is_manual'),
        'mode_auto': state.get('is_auto'), 'charging': state.get('charging'),
        'current_a': output.get('current'), 'voltage_v': output.get('voltage'),
        'sheet_position': state.get('sheet_position'), 'errors': alarms.get('errors', []),
        'charger_state': raw.get('state'),
        'raw': raw,  # source values for operator review; not AMR BMS
    }
