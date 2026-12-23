"""API4151 routing, guarded OFF/clear/ON, diagnostics and cancellation."""
import asyncio
import copy
import json

import pytest

from seer_client.commands import COMMAND_CATALOG
from seer_client.connection import SeerPortConnection
from seer_client.protocol import ApiNumber, ApiPort, SeerApiError, HEADER_SIZE, pack_message, unpack_header, response_type_for
from test_motor_recovery_v20 import make_client, motor_writes, alarm, first_failure_then_operator_stop




def install_clear_wire(client, wire, *, ack=None, sticky=False, hook=None):
    """Fault disappears only from 4151, never merely from 6201 enable."""
    original = wire.request
    wire.sticky = True
    cleared = set()
    async def request(api, body, **kw):
        if int(api) != 4151:
            return await original(api, body, **kw)
        if hook is not None:
            await hook()
        preflight = kw.get('before_send')
        if preflight:
            veto = preflight()
            if veto is not None:
                return veto
        wire.sent.append((int(api), dict(body)))
        assert body['motor_name'] in ('Motor', 'Motor1')
        assert wire.enabled.get(body['motor_name']) is False
        reply = {'ret_code': 0} if ack is None else ack
        if isinstance(reply, Exception):
            raise reply
        if isinstance(reply, dict) and type(reply.get('ret_code')) is int and reply['ret_code'] == 0:
            cleared.add(body['motor_name'])
            if not sticky and cleared == {'Motor', 'Motor1'}:
                wire.alarms['errors'] = []
        return copy.deepcopy(reply)
    wire.request = request


def test_api_number_route_fields_and_response_hex_match_request_offset():
    spec = COMMAND_CATALOG['clear_motor_fault']
    assert spec.api == ApiNumber.CONFIG_MOTOR_CLEAR_FAULT == 4151 == 0x1037
    assert spec.port == ApiPort.CONFIG == 19207
    assert spec.required == ('motor_name',) and not spec.optional
    assert response_type_for(4151) == 14151 == 0x3747
















@pytest.mark.asyncio
async def test_real_protocol_accepts_14151_response_and_exact_motor_name(monkeypatch):
    received = []
    async def handle(reader, writer):
        try:
            length, sequence, api = unpack_header(await reader.readexactly(HEADER_SIZE))
            body = json.loads(await reader.readexactly(length))
            received.append((api, body))
            writer.write(pack_message(sequence, 14151, {'ret_code': 0}))
            await writer.drain()
        finally:
            writer.close()
            await writer.wait_closed()
    server = await asyncio.start_server(handle, '127.0.0.1', 0)
    connection = SeerPortConnection('127.0.0.1', server.sockets[0].getsockname()[1],
                                    allow_legacy_echo_response=False)
    c, _wire = make_client(monkeypatch)
    c._ports[ApiPort.CONFIG] = connection
    try:
        await connection.connect()
        assert await c.send_command('clear_motor_fault', motor_name='Motor1') == {'ret_code': 0}
        assert received == [(4151, {'motor_name': 'Motor1'})]
    finally:
        await connection.disconnect()
        server.close()
        await server.wait_closed()












