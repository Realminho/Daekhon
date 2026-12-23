"""SEER charger AppCharger/setControl control client.

Confirmed by user's SEER support: charger IP TCP port 19106, 16-byte RoboKit
header, command type 1001. An API reply is NOT evidence of a physical mode
change; read back charger status separately before asserting an outcome.
"""
from __future__ import annotations
import json
import math
import socket
import struct
import time
from typing import Dict

from .charge_watch_log import charger_exchange, exchange_stage

CHARGER_CONTROL_PORT = 19106
CHARGER_CONTROL_API = 1001
ROBOSHOP_SERIAL = 0  # RoboShop screen: Number=0 (old WebUI used 1).
# RoboShop capture: 5A 01 | number(2) | combined length(4) | reply/req type(2)
# | original request type(2) | request JSON byte count(2) | reserved(2)
_RBK_HEADER = struct.Struct("!BBHIHHHH")
_MAX_RBK_BODY = 1024 * 1024

ACTIONS = {
    "manual_mode": "수동 모드",
    "automatic_mode": "자동 모드",
    "start_charge": "충전 시작",
    "stop_charge": "충전 중지",
}


def _operation_deadline(total_timeout_s):
    if total_timeout_s is None:
        return None
    budget = float(total_timeout_s)
    if not math.isfinite(budget) or budget <= 0.:
        raise ValueError('total_timeout_s must be finite and positive')
    return time.monotonic() + budget


def _remaining_timeout(configured, deadline):
    if deadline is None:
        return configured
    remaining = deadline - time.monotonic()
    if remaining <= 0.:
        raise socket.timeout('ChargerApp total operation timeout')
    return min(float(configured), remaining)


class _DeadlineSocket:
    """Keep a single wall-clock budget across fragmented TCP reads/writes."""
    def __init__(self, sock, deadline):
        self.sock, self.deadline = sock, deadline
        self.timeout = None

    def settimeout(self, value):
        self.timeout = value
        self._refresh()

    def _refresh(self):
        remaining = self.deadline - time.monotonic()
        if remaining <= 0.:
            raise socket.timeout('ChargerApp total operation timeout')
        self.sock.settimeout(remaining if self.timeout is None else min(float(self.timeout), remaining))

    def recv(self, count):
        self._refresh()
        return self.sock.recv(count)

    def sendall(self, data):
        self._refresh()
        return self.sock.sendall(data)


def build_charger_control_payload(action: str, *, manual_mode_for_stop: bool = True) -> dict:
    """Represent requested final charger settings using SEER's boolean fields.

    SEER exposes distinct start_charging and stop_charging flags. Do not
    equate a mode request with a charging stop. Read physical state on 19106.
    """
    if action not in ACTIONS:
        raise ValueError("지원하지 않는 ChargerApp 요청")
    manual = (action != "automatic_mode")
    if action == "stop_charge":
        manual = bool(manual_mode_for_stop)
    # Align the wire JSON key spellings with the RoboShop example supplied
    # by SEER. The spaces are *inside* the quoted field names in that example.
    # We do not combine mode-change and charging-start into one operation:
    # WebUI's separate buttons stay separate, to avoid accidental charging.
    # Both flags are explicitly transmitted. A manual charge START must
    # assert start_charging=True, stop_charging=False; a STOP must do the
    # reverse. Mode-only requests assert neither flag.
    req = {
        "manual_mode_switching": manual,
        "start_charging": action == "start_charge",
        "stop_charging": action == "stop_charge",
        "line_charging ": False,
        "clean_up_mistakes ": False,
    }
    return {"node_name": "AppCharger", "service_name": "setControl", "request": req}


def compare_roboshop_control_payload(payload: dict) -> dict:
    """Display-only comparison with the user's RoboShop example; NO sends."""
    reference = {
        "node_name": "AppCharger", "service_name": "setControl",
        "request": {
            "manual_mode_switching": True, "start_charging": True,
            "line_charging ": False, "clean_up_mistakes ": False,
        },
    }
    actual = payload.get("request", {}) if isinstance(payload, dict) else {}
    example = reference["request"]
    differences = [
        {"field": field, "roboshop": value, "webui": actual.get(field, "<missing>")}
        for field, value in example.items() if actual.get(field) != value
    ]
    extras = [{"field": k, "webui": v, "reason": "explicit start/stop mutual-exclusion flag"}
              for k, v in actual.items() if k not in example]
    return {
        "roboshop_example": reference,
        "request_matches_example": not differences and not extras,
        "differences": differences, "extra_fields": extras,
        "note": "RoboShop 기존 예제는 stop_charging 필드를 생략하지만, 요청에 따라 WebUI는 start_charging/stop_charging을 모두 명시합니다. 공백 포함 필드명은 유지합니다.",
    }



def _encode_roboshop_json(payload: dict) -> bytes:
    """Match the vendor RoboShop JSON's actual *wire bytes*, including spaces.

    The original RoboShop start sample omitted stop_charging and was 226
    bytes. Explicitly supplying stop_charging changes packet length; this is
    intentional. Preserve quoted key spellings including trailing blanks.
    """
    if payload.get("node_name") != "AppCharger":
        raise ValueError("Only AppCharger is allowed on this charger interface")
    service = payload.get("service_name")
    if service == "getStatus":
        return b'{\n  "node_name":"AppCharger",\n  "service_name":"getStatus",\n  "request":{}\n}'
    if service != "setControl":
        raise ValueError("Unsupported AppCharger service")
    req = payload.get("request", {})
    for key in ("manual_mode_switching", "start_charging", "stop_charging", "line_charging ", "clean_up_mistakes "):
        if type(req.get(key)) is not bool:
            raise ValueError(f"invalid charger control boolean: {key!r}")
    if req["start_charging"] and req["stop_charging"]:
        raise ValueError("start_charging and stop_charging cannot both be true")
    def literal(key):
        return "true" if req[key] else "false"
    # Keep vendor field spellings (including documented trailing spaces),
    # while explicitly including both start/stop booleans in every request.
    wire = ('{\n'
            '  "node_name":"AppCharger",\n'
            '  "service_name":"setControl",\n'
            '  "request":{\n'
            f'    "manual_mode_switching":{literal("manual_mode_switching")}, \n'
            f'    "start_charging":{literal("start_charging")},         \n'
            f'    "stop_charging":{literal("stop_charging")},         \n'
            f'    "line_charging ":{literal("line_charging ")},          \n'
            f'    "clean_up_mistakes ":{literal("clean_up_mistakes ")}      ')
    wire += '\n  }\n}'
    return wire.encode('utf-8')


def build_robokit16_control_packet(payload: dict, message_type: int = CHARGER_CONTROL_API, *, serial: int = ROBOSHOP_SERIAL) -> bytes:
    """Recreate the precise 16-byte RoboShop header + JSON body."""
    if message_type != CHARGER_CONTROL_API:
        raise ValueError("ChargerApp API type must be 1001")
    if not 0 <= serial <= 65535:
        raise ValueError("invalid serial")
    data = _encode_roboshop_json(payload)
    if len(data) > 65535:
        raise ValueError("request JSON exceeds RBK16 length limit")
    return _RBK_HEADER.pack(0x5A, 1, serial, len(data), message_type,
                            message_type, len(data), 0) + data


class _PartialReadError(ConnectionError):
    """Capture bytes received before an incomplete socket read."""
    def __init__(self, reason: str, partial: bytes):
        super().__init__(reason)
        self.partial = partial
        self.reason = reason


def _read_exact(conn: socket.socket, length: int) -> bytes:
    pieces = []
    missing = length
    while missing:
        try:
            part = conn.recv(missing)
        except socket.timeout as exc:
            raise _PartialReadError("timeout", b"".join(pieces)) from exc
        except OSError as exc:
            raise _PartialReadError(f"socket_error:{type(exc).__name__}:{exc}", b"".join(pieces)) from exc
        if not part:
            raise _PartialReadError("connection_closed", b"".join(pieces))
        pieces.append(part)
        missing -= len(part)
    return b"".join(pieces)


def _decode_reply_and_echo(body: bytes, data_length: int, request_json_length: int,
                           expected_request_json: bytes) -> tuple[dict, str]:
    """Split RoboShop response DATA and echoed request JSON in either wire order.

    RoboShop's response length is combined DATA + request JSON bytes. Both
    sections are individual JSON values. The operator's real capture proves
    0x04C4 = 1144 status DATA + 76 original request JSON. The server may
    place the original JSON before or after DATA; do not guess by position.
    The echo MUST describe the original request, or the reply is rejected.
    """
    expected = json.loads(expected_request_json.decode("utf-8"))
    candidates = (
        ("data-then-request-echo", body[:data_length], body[data_length:]),
        ("request-echo-then-data", body[request_json_length:], body[:request_json_length]),
    )
    errors = []
    for order, raw_reply, raw_echo in candidates:
        try:
            reply = json.loads(raw_reply.decode("utf-8"))
            echo = json.loads(raw_echo.decode("utf-8"))
        except (UnicodeError, ValueError) as exc:
            errors.append(f"{order}: {type(exc).__name__}: {exc}")
            continue
        if not isinstance(reply, dict):
            errors.append(f"{order}: 응답이 JSON 객체가 아님")
            continue
        if echo != expected:
            errors.append(f"{order}: 반사된 요청 JSON이 송신 요청과 다름")
            continue
        return reply, order
    raise ValueError("; ".join(errors))


def _read_robokit16_response(conn: socket.socket, *, serial: int, request_type: int,
                             request_json_length: int, operation: str = "control",
                             expected_request_json: bytes | None = None) -> dict:
    """Decode RoboShop response without treating echoed request JSON as DATA.

    RoboShop's combined length (e.g. 0x04C4 = 1144 DATA + 76 request
    JSON) is NOT the number of status JSON bytes. Some firmware variants
    transmit reply DATA first, while others put the echoed request first.
    Only read DATA length initially: this also supports devices that only
    transmit DATA despite advertising the combined length. Never read an
    additional 76 bytes once a complete status/ret_code JSON was decoded.
    """
    try:
        raw_header = _read_exact(conn, 16)
    except _PartialReadError as exc:
        stage = "RESPONSE_HEADER_TIMEOUT" if exc.reason == "timeout" else "RESPONSE_HEADER_INCOMPLETE"
        return {"stage": stage, "recognized": False, "acknowledged": False,
                "response_hex": exc.partial.hex(), "response_json": None,
                "received_bytes": len(exc.partial), "response_header": None,
                "detail": f"응답 헤더 미완료 ({len(exc.partial)}/16 bytes, {exc.reason})"}

    sync, version, response_serial, combined_len, response_type, echo_type, echo_json_len, reserved = _RBK_HEADER.unpack(raw_header)
    data_length = combined_len - echo_json_len
    header_info = {"sync": f"0x{sync:02X}", "version": version,
                   "serial": response_serial, "body_length": combined_len,
                   "api_number": response_type, "expected_api_number": request_type + 10000,
                   "request_api_number": echo_type, "request_json_length": echo_json_len,
                   "data_length": data_length, "reserved": reserved,
                   "header_hex": raw_header.hex().upper(),
                   "roboshop_reference": {"type": 11001, "number": 0,
                       "request_type": 1001, "control_json_length": 226,
                       "status_json_length": 76}}
    if (sync != 0x5A or version != 1 or response_serial != serial or
            response_type != request_type + 10000 or echo_type != request_type or
            echo_json_len != request_json_length or reserved != 0 or
            combined_len > _MAX_RBK_BODY or data_length <= 0 or
            expected_request_json is None or len(expected_request_json) != request_json_length):
        return {"stage": "RESPONSE_HEADER_MISMATCH", "recognized": False,
                "acknowledged": False, "response_hex": raw_header.hex(),
                "response_json": None, "received_bytes": 16,
                "response_header": header_info,
                "detail": f"응답 헤더 불일치: {header_info}"}

    try:
        first_chunk = _read_exact(conn, data_length)
    except _PartialReadError as exc:
        stage = "RESPONSE_DATA_TIMEOUT" if exc.reason == "timeout" else "RESPONSE_DATA_INCOMPLETE"
        return {"stage": stage, "recognized": True, "acknowledged": False,
                "response_hex": (raw_header + exc.partial).hex(), "response_json": None,
                "received_bytes": 16 + len(exc.partial), "response_header": header_info,
                "detail": f"응답 DATA 미완료 ({len(exc.partial)}/{data_length} bytes, {exc.reason})"}

    wire_bytes = first_chunk
    parsed = None
    decode_error = None
    try:
        first_json = json.loads(first_chunk.decode("utf-8"))
        # If the first chunk already contains a complete response, do NOT
        # block waiting for an echo that some charger firmware omits.
        if isinstance(first_json, dict) and ("status" in first_json or "ret_code" in first_json):
            parsed = first_json
            header_info["body_order"] = "data-first"
            header_info["echo_validated"] = False  # no echo consumed
        else:
            decode_error = "first chunk contains no status/ret_code"
    except (UnicodeError, ValueError) as exc:
        decode_error = f"{type(exc).__name__}: {exc}"

    if parsed is None:
        # DATA may follow the echoed request (opposite order to old parser).
        # Acquire only the remaining request JSON length, then check both
        # layouts AND validate any echoed JSON against our actual request.
        try:
            last_chunk = _read_exact(conn, echo_json_len)
        except _PartialReadError as exc:
            stage = "RESPONSE_DATA_TIMEOUT" if exc.reason == "timeout" else "RESPONSE_DATA_INCOMPLETE"
            return {"stage": stage, "recognized": True, "acknowledged": False,
                    "response_hex": (raw_header + first_chunk + exc.partial).hex(),
                    "response_json": None, "received_bytes": 16 + len(first_chunk) + len(exc.partial),
                    "response_header": header_info,
                    "detail": (f"DATA JSON 첫 구간 해석 실패({decode_error}); "
                               f"추가 요청 JSON 영역 미완료 ({len(exc.partial)}/{echo_json_len} bytes, {exc.reason})")}
        wire_bytes = first_chunk + last_chunk
        try:
            parsed, order = _decode_reply_and_echo(wire_bytes, data_length, echo_json_len, expected_request_json)
            header_info["body_order"] = order
            header_info["echo_validated"] = True
        except (UnicodeError, ValueError) as exc:
            return {"stage": "RESPONSE_JSON_INVALID", "recognized": True,
                    "acknowledged": False, "response_hex": (raw_header + wire_bytes).hex(),
                    "response_json": None, "received_bytes": 16 + len(wire_bytes),
                    "response_header": header_info,
                    "detail": f"응답 DATA/요청 JSON 분리 실패: {exc}; first={decode_error}"}

    ret_code = parsed.get("ret_code")
    code_present = "ret_code" in parsed
    status_obj = parsed.get("status")
    status_valid = (isinstance(status_obj, dict)
                    and (type(status_obj.get("is_manual")) is bool
                         or type(status_obj.get("is_auto")) is bool)
                    and any(k in status_obj for k in
                            ("charging_mode", "output_voltage", "output_current", "charging_time")))
    if operation == "status":
        success = bool(status_valid and (not code_present or (type(ret_code) is int and ret_code == 0)))
        stage = ("STATUS_OK" if success else
                 "API_REJECTED" if code_present and (type(ret_code) is not int or ret_code != 0) else
                 "STATUS_INVALID")
        detail = ("AppCharger/getStatus 정상 상태 수신 (제어 명령 없음)" if success else
                  f"충전기 API 거절: ret_code={ret_code!r}" if stage == "API_REJECTED" else
                  "상태 조회 응답에 유효한 status 필드가 없음")
        ack = success
    else:
        ack = type(ret_code) is int and ret_code == 0
        stage = "API_ACK" if ack else ("API_REJECTED" if code_present else "API_NO_ACK")
        detail = ("API 수락 (실제 상태 확인 필요)" if ack else
                  f"충전기 제어 요청 거절: ret_code={ret_code!r}" if code_present else
                  "제어 API의 ret_code가 없음: 명령 수락 여부 미확인")
    return {"stage": stage, "recognized": True, "acknowledged": ack,
            "status_valid": bool(status_valid), "read_success": bool(ack) if operation == "status" else False,
            "response_hex": (raw_header + wire_bytes).hex(), "response_json": parsed,
            "received_bytes": 16 + len(wire_bytes), "response_header": header_info,
            "ret_code": ret_code, "detail": detail}


def _validate_charger_ip(charger_ip: str) -> None:
    import ipaddress
    try:
        ipaddress.IPv4Address(str(charger_ip or ""))
    except ipaddress.AddressValueError as exc:
        raise ValueError("충전기 IPv4 주소를 먼저 등록하세요") from exc


def probe_charger_control_port(charger_ip: str, *, port: int = CHARGER_CONTROL_PORT,
                               timeout: float = 2.0) -> dict:
    """TCP handshake only; NO header, JSON, or charger control command is sent."""
    _validate_charger_ip(charger_ip)
    start = time.monotonic()
    try:
        with socket.create_connection((charger_ip, int(port)), timeout=timeout):
            pass
    except OSError as exc:
        return {"connected": False, "stage": "TCP_CONNECT_FAILED",
                "ip": charger_ip, "port": int(port),
                "elapsed_ms": round((time.monotonic()-start)*1000, 1),
                "error": f"{type(exc).__name__}: {exc}", "command_sent": False}
    return {"connected": True, "stage": "TCP_CONNECTED_ONLY",
            "ip": charger_ip, "port": int(port),
            "elapsed_ms": round((time.monotonic()-start)*1000, 1),
            "command_sent": False,
            "note": "TCP 포트 연결만 확인. ChargerApp 서비스 확인이나 제어 성공을 의미하지 않음"}


def build_charger_control_preview(action: str, *, manual_mode_for_stop: bool = True) -> dict:
    """Local-only diagnostic packet preview; NO network activity."""
    payload = build_charger_control_payload(action, manual_mode_for_stop=manual_mode_for_stop)
    data = build_robokit16_control_packet(payload)
    return {"request_hex": data.hex(), "request_bytes": len(data),
            "request_header": {"sync": "0x5A", "version": 1, "serial": ROBOSHOP_SERIAL,
                               "body_length": len(data)-16, "api_number": CHARGER_CONTROL_API,
                               "request_api_number": CHARGER_CONTROL_API,
                               "request_json_length": len(data)-16,
                               "header_hex": data[:16].hex().upper()},
            "payload": payload, "roboshop_comparison": compare_roboshop_control_payload(payload)}


@charger_exchange('control')
def send_charger_control(
    charger_ip: str,
    action: str,
    *,
    port: int = CHARGER_CONTROL_PORT,
    protocol: str = "rbk16",
    message_type: int = CHARGER_CONTROL_API,
    manual_mode_for_stop: bool = True,
    connect_timeout_s: float = 2.0,
    response_timeout_s: float = 6.0,
    total_timeout_s: float | None = None,
    before_send=None,
) -> Dict[str, object]:
    """Transmit RBK16 API 1001; report TCP/sent/reply/physical state separately."""
    _validate_charger_ip(charger_ip)
    if protocol != "rbk16":
        raise ValueError("ChargerApp는 지원 확인된 RBK16 형식만 사용합니다")
    try:
        selected_number = int(message_type)
    except (TypeError, ValueError) as exc:
        raise ValueError("ChargerApp 제어 API 번호는 1001입니다") from exc
    payload = build_charger_control_payload(action, manual_mode_for_stop=manual_mode_for_stop)
    data = build_robokit16_control_packet(payload, selected_number)
    start = time.monotonic()
    deadline = _operation_deadline(total_timeout_s)
    connect_ms = None
    sent_ms = None
    exchange_stage('CONNECTING', payload=payload)
    with socket.create_connection((charger_ip, int(port)), timeout=_remaining_timeout(connect_timeout_s, deadline)) as sock:
        exchange_stage('CONNECTED')
        conn = _DeadlineSocket(sock, deadline) if deadline is not None else sock
        connect_ms = round((time.monotonic()-start)*1000, 1)
        conn.settimeout(response_timeout_s)
        if before_send is not None:before_send()
        conn.sendall(data)
        exchange_stage('REQUEST_SENT')
        sent_ms = round((time.monotonic()-start)*1000, 1)
        response = _read_robokit16_response(conn, serial=ROBOSHOP_SERIAL, request_type=selected_number, request_json_length=len(data)-16, operation="control", expected_request_json=data[16:])
        exchange_stage('REPLY_RECEIVED')
    ack = bool(response["acknowledged"])
    return {
        "sent": True, "verified": False, "acknowledged": ack,
        "protocol": "rbk16", "message_type": selected_number,
        "charger_ip": charger_ip, "port": int(port),
        "request_hex": data.hex(), "request_bytes": len(data),
        "request_header": {"sync": "0x5A", "version": 1, "serial": ROBOSHOP_SERIAL,
                           "body_length": len(data)-16, "api_number": selected_number,
                           "request_api_number": selected_number,
                           "request_json_length": len(data)-16,
                           "header_hex": data[:16].hex().upper()},
        "roboshop_comparison": compare_roboshop_control_payload(payload),
        "response_hex": response["response_hex"],
        "response_json": response["response_json"],
        "response_header": response.get("response_header"),
        "response_bytes": response.get("received_bytes", 0),
        "response_stage": response["stage"],
        "protocol_recognized": response["recognized"],
        "elapsed_ms": round((time.monotonic()-start)*1000, 1),
        "tcp_connected_ms": connect_ms,
        "request_sent_ms": sent_ms,
        "response_timeout_s": float(response_timeout_s),
        "action": action, "payload": payload, "ret_code": response.get("ret_code"),
        "message": f"{ACTIONS[action]} 요청: {response['detail']} · 실제 충전기 상태 미확인",
    }


@charger_exchange('read')
def read_charger_app_status(
    charger_ip: str, *, port: int = CHARGER_CONTROL_PORT,
    connect_timeout_s: float = 2.0, response_timeout_s: float = 6.0,
    total_timeout_s: float | None = None,
) -> dict:
    """Read-only AppCharger/getStatus on TCP 19106 (RoboShop matching JSON).

    Uses the existing 16-byte RBK framing and API 1001. The raw JSON is
    retained for verification against the device model, and a nonzero ret_code
    is NEVER accepted as a successful read. Does not modify charger mode.
    """
    _validate_charger_ip(charger_ip)
    payload = {"node_name": "AppCharger", "service_name": "getStatus", "request": {}}
    packet = build_robokit16_control_packet(payload)
    start = time.monotonic()
    deadline = _operation_deadline(total_timeout_s)
    exchange_stage('CONNECTING')
    with socket.create_connection((charger_ip, int(port)), timeout=_remaining_timeout(connect_timeout_s, deadline)) as sock:
        exchange_stage('CONNECTED')
        conn = _DeadlineSocket(sock, deadline) if deadline is not None else sock
        connect_ms = round((time.monotonic() - start) * 1000, 1)
        conn.settimeout(response_timeout_s)
        conn.sendall(packet)
        exchange_stage('REQUEST_SENT')
        sent_ms = round((time.monotonic() - start) * 1000, 1)
        reply = _read_robokit16_response(conn, serial=ROBOSHOP_SERIAL, request_type=CHARGER_CONTROL_API, request_json_length=len(packet)-16, operation="status", expected_request_json=packet[16:])
        exchange_stage('REPLY_RECEIVED')
    return {
        "charger_ip": charger_ip, "port": int(port),
        "protocol": "rbk16", "message_type": CHARGER_CONTROL_API,
        "request_json": payload,
        "request_header": {"sync": "0x5A", "version": 1, "serial": ROBOSHOP_SERIAL,
                           "body_length": len(packet)-16, "api_number": CHARGER_CONTROL_API,
                           "request_api_number": CHARGER_CONTROL_API,
                           "request_json_length": len(packet)-16,
                           "header_hex": packet[:16].hex().upper()},
        "roboshop_header_reference": {"request_serial": 0, "response_serial": 0, "response_api": 11001,
             "control_request_header_hex": "5A010000000000E203E903E900E20000",
             "control_response_header_hex": "5A0100000000011B2AF903E900E20000",
             "status_request_header_hex": "5A0100000000004C03E903E9004C0000",
             "status_response_header_hex": "5A010000000004D02AF903E9004C0000"},
        "previous_webui_request_serial": 1,
        "request_hex": packet.hex(),
        "response_json": reply.get("response_json"),
        "response_header": reply.get("response_header"),
        "response_stage": reply.get("stage"), "response_hex": reply.get("response_hex"),
        "ret_code": reply.get("ret_code"),
        "protocol_recognized": bool(reply.get("recognized", False)),
        "acknowledged": bool(reply.get("acknowledged", False)),
        "read_success": bool(reply.get("read_success", False)),
        "status": reply.get("response_json", {}).get("status") if isinstance(reply.get("response_json"), dict) else None,
        "elapsed_ms": round((time.monotonic() - start) * 1000, 1),
        "tcp_connected_ms": connect_ms, "request_sent_ms": sent_ms,
        "detail": reply.get("detail", ""),
        "read_only": True, "command_sent": False,
    }
