"""No-hardware manual ChargerApp interlock/feedback tests."""
import unittest
from unittest.mock import patch
from seer_client import webui


class Do2BeforeChargeTests(unittest.TestCase):
    def test_do2_on_confirmed_before_start_charge_api(self):
        calls = []
        def fake_status(*args):
            return {"read_success": True, "response_json": {
                "status": {"is_manual": True, "is_auto": False,
                    "output_current": (11.6 if "start_charge" in calls else 0.0),
                    "charging_mode": ("MANUAL_ELECTRODE_CHARGING" if "start_charge" in calls else "NOT_CHARGING")},
                "init_status": {"start_charging": "start_charge" in calls}
            }}
        def do_on(*args):
            calls.append("DO2 ON/feedback")
            return {"known": True, "state": True}
        def send(*args, **kwargs):
            calls.append(args[1])
            return {"acknowledged": True, "sent": True, "ret_code": 0, "message": "ACK"}
        with (patch.object(webui, "_charger_do_feedback", return_value={"known": True,"state": False}),
              patch.object(webui, "_charger_do_on_vda", side_effect=do_on),
              patch.object(webui, "read_charger_app_status", side_effect=fake_status),
              patch.object(webui, "send_charger_control", side_effect=send)):
            result = webui._charger_execute_sequence(None, "robot", "192.168.1.41", "start_charge", 2, True)
        self.assertEqual(calls, ["DO2 ON/feedback", "start_charge"])
        self.assertTrue(result["verified"])
        self.assertTrue(result["acknowledged"])

    def test_on_failure_prevents_start_charge_api(self):
        calls = []
        def fake_status(*args):
            return {"read_success": True, "response_json": {
                "status": {"is_manual": True, "output_current": 0, "charging_mode": "NOT_CHARGING"},
                "init_status": {"start_charging": False}
            }}
        with (patch.object(webui, "_charger_do_feedback", return_value={"known": True,"state": False}),
              patch.object(webui, "_charger_do_on_vda", side_effect=webui.ChargerSequenceBlocked("no feedback", "DO2_ON_NOT_CONFIRMED")),
              patch.object(webui, "read_charger_app_status", side_effect=fake_status),
              patch.object(webui, "send_charger_control", side_effect=lambda *a, **kw: calls.append(a))):
            with self.assertRaises(webui.ChargerSequenceBlocked):
                webui._charger_execute_sequence(None, "robot", "192.168.1.41", "start_charge", 2, True)
        self.assertEqual(calls, [])

    def test_ack_without_physical_change_is_pending_not_api_failure(self):
        state = {"read_success": True, "response_json": {
            "status": {"is_manual": False, "is_auto": False,
                       "output_current": 0.0, "charging_mode": "NOT_CHARGING"},
            "init_status": {"start_charging": False}
        }}
        with (patch.object(webui, "read_charger_app_status", return_value=state),
              patch.object(webui, "send_charger_control", return_value={"acknowledged": True, "sent": True, "ret_code": 0, "message": "ACK"}),
              patch.object(webui.time, "sleep", return_value=None)):
            result = webui._charger_execute_sequence(None, "robot", "192.168.1.41", "manual_mode", 2, False)
        self.assertTrue(result["acknowledged"])
        self.assertFalse(result["verified"])
        self.assertTrue(result["verification_pending"])
        self.assertIn("실제 상태 반영 확인 중", result["message"])


if __name__ == "__main__":
    unittest.main()
