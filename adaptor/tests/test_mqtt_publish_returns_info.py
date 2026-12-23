"""발행 결과 핸들을 호출부까지 돌려준다.

rebootHost 는 FINISHED 를 보낸 뒤 호스트를 내리므로 전송 완료를 확인해야 한다.
지금은 paho 의 반환값을 버려서 확인할 방법 자체가 없다. 기존 호출부는 반환값을
쓰지 않으므로 영향이 없다.
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # adaptor/ on path

from protocol.vda5050_3_0.transport import Vda5050V3Transport


class FakeInfo:
    def __init__(self):
        self.waited = None

    def wait_for_publish(self, timeout=None):
        self.waited = timeout


class FakeMqtt:
    def __init__(self):
        self.info = FakeInfo()
        self.calls = []

    def publish(self, topic, payload=None, qos=0, retain=False, use_prefix=True):
        self.calls.append((topic, qos, retain))
        return self.info


class TransportReturnTest(unittest.TestCase):
    def test_publish_returns_the_broker_handle(self):
        mqtt = FakeMqtt()
        transport = Vda5050V3Transport(mqtt)
        self.assertIs(transport.publish("state", {"a": 1}, qos=1), mqtt.info)

    def test_publish_state_returns_the_broker_handle(self):
        mqtt = FakeMqtt()
        transport = Vda5050V3Transport(mqtt)
        self.assertIs(transport.publish_state({"a": 1}, qos=1), mqtt.info)
        self.assertEqual(mqtt.calls[0][1], 1)


if __name__ == "__main__":
    unittest.main()
