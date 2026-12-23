"""reboot_available() — logind CanReboot 조회와 TTL.

기동 시 1회만 조회하면, 폴킷을 깔고 나서도 어댑터를 재시작하기 전까지
remedy=manualPowerCycle 이 유지된다. 그래서 TTL 과 실패 시 무효화가 필요하다.
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # adaptor/ on path

from core import host_health


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class Probe:
    def __init__(self, *answers):
        self.answers = list(answers)
        self.calls = 0

    def __call__(self):
        self.calls += 1
        return self.answers[min(self.calls - 1, len(self.answers) - 1)]


class RebootAvailableTest(unittest.TestCase):
    def setUp(self):
        host_health.invalidate_reboot_available()

    def tearDown(self):
        host_health.invalidate_reboot_available()

    def test_yes_is_available(self):
        self.assertTrue(host_health.reboot_available(probe=Probe("yes"), now=Clock()))

    def test_challenge_is_not_available(self):
        """challenge = 대화형 인증 필요. 데몬은 응답할 수 없으므로 거짓이다."""
        self.assertFalse(
            host_health.reboot_available(probe=Probe("challenge"), now=Clock())
        )

    def test_na_is_not_available(self):
        self.assertFalse(host_health.reboot_available(probe=Probe("na"), now=Clock()))

    def test_probe_failure_is_not_available(self):
        self.assertFalse(host_health.reboot_available(probe=Probe(""), now=Clock()))

    def test_result_is_cached_within_ttl(self):
        probe, clock = Probe("yes"), Clock()
        host_health.reboot_available(probe=probe, now=clock)
        clock.t += host_health.REBOOT_TTL_SEC - 1
        host_health.reboot_available(probe=probe, now=clock)
        self.assertEqual(probe.calls, 1)

    def test_cache_expires_after_ttl(self):
        """폴킷 설치 후 어댑터 재시작 없이도 결과가 갱신돼야 한다."""
        probe, clock = Probe("challenge", "yes"), Clock()
        self.assertFalse(host_health.reboot_available(probe=probe, now=clock))
        clock.t += host_health.REBOOT_TTL_SEC + 1
        self.assertTrue(host_health.reboot_available(probe=probe, now=clock))
        self.assertEqual(probe.calls, 2)

    def test_invalidate_forces_requery(self):
        probe, clock = Probe("yes"), Clock()
        host_health.reboot_available(probe=probe, now=clock)
        host_health.invalidate_reboot_available()
        host_health.reboot_available(probe=probe, now=clock)
        self.assertEqual(probe.calls, 2)

    def test_negative_delta_invalidates_cache(self):
        """시계 도메인이 섞이면 델타가 음수가 되고, 히트로 잘못 읽혀 낡은 값이 영구 고착된다."""
        probe = Probe("yes", "challenge")
        clock_large = Clock()
        clock_large.t = 1e9  # 가짜 clock으로 캐시를 채움
        self.assertTrue(host_health.reboot_available(probe=probe, now=clock_large))
        # 작은 실제 시간으로 호출하면 델타가 음수 — 캐시는 무효여야 하고 probe가 다시 불려야 함
        clock_small = Clock()
        clock_small.t = 246492.3  # time.monotonic() 수준의 작은 값
        self.assertFalse(host_health.reboot_available(probe=probe, now=clock_small))
        self.assertEqual(probe.calls, 2)

    def test_false_result_is_cached_within_ttl(self):
        """음성 답변도 TTL 안에서 캐시되므로 다시 묻지 않는다."""
        probe, clock = Probe("challenge"), Clock()
        self.assertFalse(host_health.reboot_available(probe=probe, now=clock))
        clock.t += host_health.REBOOT_TTL_SEC - 1
        self.assertFalse(host_health.reboot_available(probe=probe, now=clock))
        self.assertEqual(probe.calls, 1)


if __name__ == "__main__":
    unittest.main()
