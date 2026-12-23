"""diagnose() — 워치독 결론을 errorReferences 용 문자열 dict 로 조립한다.

어댑터가 새로 판정하는 것은 remedy 한 줄뿐이고 입력은 전부 워치독의 결론이다.
"""
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # adaptor/ on path

from core import host_health


def clock():
    return 1000.0


class DiagnoseTest(unittest.TestCase):
    def setUp(self):
        host_health.invalidate_reboot_available()
        host_health.invalidate_diagnose()
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)
        (self.root / "run").mkdir()
        (self.root / "usb").mkdir()
        (self.root / "dev").mkdir()

    def tearDown(self):
        self._tmp.cleanup()
        host_health.invalidate_reboot_available()
        host_health.invalidate_diagnose()

    def run_diagnose(self, robot_ip="127.0.0.1", can_reboot="yes"):
        host_health.invalidate_diagnose()
        return host_health.diagnose(
            robot_ip,
            run_dir=str(self.root / "run"),
            serial_glob=str(self.root / "dev" / "ttyUSB*"),
            usb_dir=str(self.root / "usb"),
            reboot_probe=lambda: can_reboot,
            now=clock,
        )

    def test_hub_failure_recommends_host_reboot(self):
        """2026-08-20 .61 고장: ttyUSB 0, USB 다운스트림 0, 재바인드 소진 래치."""
        (self.root / "run" / "urobot-watchdog.rebinds").write_text("3\n")
        (self.root / "run" / "urobot-watchdog.gaveup").write_text("serial=absent\n")
        (self.root / "usb" / "usb1").mkdir()
        out = self.run_diagnose()
        self.assertEqual(out["serialPorts"], "0")
        self.assertEqual(out["usbDownstream"], "0")
        self.assertEqual(out["watchdogRebinds"], "3")
        self.assertEqual(out["watchdogGaveUp"], "serial=absent")
        self.assertEqual(out["remedy"], "hostReboot")

    def test_no_latch_means_no_remedy(self):
        """자동 복구가 아직 돌고 있으면 사람이 개입할 일이 아니다."""
        (self.root / "run" / "urobot-watchdog.count").write_text("1\n")
        for name in ("ttyUSB0", "ttyUSB1", "ttyUSB2", "ttyUSB3", "ttyUSB4"):
            (self.root / "dev" / name).touch()
        out = self.run_diagnose()
        self.assertEqual(out["remedy"], "none")
        self.assertEqual(out["serialPorts"], "5")
        self.assertNotIn("watchdogGaveUp", out)

    def test_latch_without_permission_recommends_manual(self):
        """눌러도 실패하는 버튼을 안내하지 않는다."""
        (self.root / "run" / "urobot-watchdog.gaveup").write_text("serial=present\n")
        out = self.run_diagnose(can_reboot="challenge")
        self.assertEqual(out["remedy"], "manualPowerCycle")

    def test_remote_vehicle_yields_nothing(self):
        """원격 로봇에 이 호스트의 상태를 찍으면 없는 것보다 나쁘다."""
        (self.root / "run" / "urobot-watchdog.gaveup").write_text("serial=absent\n")
        self.assertEqual(self.run_diagnose(robot_ip="192.0.2.1"), {})

    def test_unset_vehicle_ip_yields_nothing(self):
        self.assertEqual(self.run_diagnose(robot_ip=""), {})

    def test_result_is_cached_within_ttl(self):
        (self.root / "run" / "urobot-watchdog.count").write_text("1\n")
        first = host_health.diagnose(
            "127.0.0.1",
            run_dir=str(self.root / "run"),
            serial_glob=str(self.root / "dev" / "ttyUSB*"),
            usb_dir=str(self.root / "usb"),
            reboot_probe=lambda: "yes",
            now=clock,
        )
        (self.root / "run" / "urobot-watchdog.count").write_text("2\n")
        second = host_health.diagnose(
            "127.0.0.1",
            run_dir=str(self.root / "run"),
            serial_glob=str(self.root / "dev" / "ttyUSB*"),
            usb_dir=str(self.root / "usb"),
            reboot_probe=lambda: "yes",
            now=clock,
        )
        self.assertEqual(second, first)

    def test_unreadable_paths_do_not_raise(self):
        """진단 수집 실패가 상태 발행을 막으면 본말이 전도된다."""
        out = host_health.diagnose(
            "127.0.0.1",
            run_dir="/nonexistent",
            serial_glob="/nonexistent/ttyUSB*",
            usb_dir="/nonexistent",
            reboot_probe=lambda: "yes",
            now=clock,
        )
        self.assertEqual(out["remedy"], "none")

    def test_negative_delta_invalidates_cache(self):
        """모듈 전역 캐시 + 호출부마다 주입 가능한 now → 시계 도메인이 섞이면 음수 델타가 히트로 읽히고, 히트는 at 을 갱신하지 않아 영구 고착된다."""
        # 큰 가짜 clock 으로 캐시를 채움
        def big_clock():
            return 5000.0

        (self.root / "run" / "urobot-watchdog.count").write_text("1\n")
        first = host_health.diagnose(
            "127.0.0.1",
            run_dir=str(self.root / "run"),
            serial_glob=str(self.root / "dev" / "ttyUSB*"),
            usb_dir=str(self.root / "usb"),
            reboot_probe=lambda: "yes",
            now=big_clock,
        )

        # 작은 가짜 clock 으로 호출 (음수 델타 유발)
        (self.root / "run" / "urobot-watchdog.count").write_text("2\n")
        second = host_health.diagnose(
            "127.0.0.1",
            run_dir=str(self.root / "run"),
            serial_glob=str(self.root / "dev" / "ttyUSB*"),
            usb_dir=str(self.root / "usb"),
            reboot_probe=lambda: "yes",
            now=clock,  # clock() = 1000.0, 음수 델타 = 1000.0 - 5000.0
        )

        # 캐시가 무효화되었으므로 count 를 다시 읽어야 함
        self.assertNotEqual(second, first)
        self.assertEqual(second["watchdogRestarts"], "2")


if __name__ == "__main__":
    unittest.main()
