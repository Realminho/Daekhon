"""Regression tests for explicit, mutually exclusive manual charge flags.

Run with: python -m unittest discover -s tests -p test_charger_start_stop_explicit_20261020.py
No network connection or physical charger control is performed.
"""
import json
import struct
import unittest

from seer_client.charger_app_manual import build_charger_control_payload, build_robokit16_control_packet

class ChargerStartStopFlags(unittest.TestCase):
    def _assert_control(self, action, start, stop, manual):
        payload = build_charger_control_payload(action)
        req = payload['request']
        self.assertIs(req['start_charging'], start)
        self.assertIs(req['stop_charging'], stop)
        self.assertIs(req['manual_mode_switching'], manual)
        packet = build_robokit16_control_packet(payload)
        magic, version, number, length, typ, source_typ, request_length, reserved = struct.unpack('!BBHIHHHH', packet[:16])
        self.assertEqual((magic, version, number, typ, source_typ, reserved), (0x5A,1,0,1001,1001,0))
        self.assertEqual(length, len(packet)-16)
        self.assertEqual(request_length, length)
        sent_req = json.loads(packet[16:].decode('utf-8'))['request']
        self.assertEqual(sent_req, req)
        self.assertIn('"start_charging":',packet[16:].decode('utf-8'))
        self.assertIn('"stop_charging":',packet[16:].decode('utf-8'))
        self.assertIn('"line_charging ":', packet[16:].decode('utf-8'))
        return payload

    def test_start(self):
        self._assert_control('start_charge', True, False, True)

    def test_stop(self):
        self._assert_control('stop_charge', False, True, True)

    def test_manual_mode_only(self):
        self._assert_control('manual_mode', False, False, True)

    def test_automatic_mode_only(self):
        self._assert_control('automatic_mode', False, False, False)

    def test_reject_conflicting_flags(self):
        payload = build_charger_control_payload('start_charge')
        payload['request']['stop_charging'] = True
        with self.assertRaises(ValueError):
            build_robokit16_control_packet(payload)

    def test_reject_missing_stop_field(self):
        payload = build_charger_control_payload('start_charge')
        payload['request'].pop('stop_charging')
        with self.assertRaises(ValueError):
            build_robokit16_control_packet(payload)

if __name__ == '__main__':
    unittest.main()
