from __future__ import annotations

from seer_client.status import SeerStatusService


class FakeClient:
    def __init__(self):
        self._battery = None
        self._battery_known = False
        self._charging = False
        self._battery_voltage = None
        self._battery_current = None


def test_one_frame_90_to_100_to_90_spike_is_suppressed():
    client = FakeClient()
    service = SeerStatusService(client)
    service._apply_battery({"battery_level": 0.90})
    assert client._battery == 90.0

    service._apply_battery({"battery_level": 1.0})
    assert client._battery == 90.0

    service._apply_battery({"battery_level": 0.90})
    assert client._battery == 90.0


def test_large_soc_change_is_accepted_after_three_consistent_samples():
    client = FakeClient()
    service = SeerStatusService(client)
    service._apply_battery({"battery_level": 0.90})
    for _ in range(2):
        service._apply_battery({"battery_level": 1.0})
        assert client._battery == 90.0
    service._apply_battery({"battery_level": 1.0})
    assert client._battery == 100.0
