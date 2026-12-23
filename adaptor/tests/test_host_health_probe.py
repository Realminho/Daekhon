"""host_health 기초 수집 — 경로 주입으로 가짜 sysfs//run 을 만들어 검증한다.

값의 근거는 2026-08-20 .61 실측이다: 정상은 ttyUSB 5개(FT4232H 4 + PL2303 1),
USB 허브 열거 실패 시 0개. 워치독 임계값은 MIN_SERIAL=4 다.
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # adaptor/ on path

from core import host_health


class LocalVehicleTest(unittest.TestCase):
    def test_loopback_is_local(self):
        self.assertTrue(host_health.is_local_vehicle("127.0.0.1"))
        self.assertTrue(host_health.is_local_vehicle("localhost"))

    def test_unroutable_address_is_not_local(self):
        # TEST-NET-1(192.0.2.0/24)은 문서화용이라 어떤 인터페이스에도 붙지 않는다.
        self.assertFalse(host_health.is_local_vehicle("192.0.2.1"))

    def test_empty_is_not_local(self):
        """미설정을 온보드로 보면 설정이 빠진 원격 배포에서 남의 호스트를 재부팅한다."""
        self.assertFalse(host_health.is_local_vehicle(""))
        self.assertFalse(host_health.is_local_vehicle(None))


class SerialCountTest(unittest.TestCase):
    def test_counts_matching_nodes(self):
        with TempTree() as root:
            for name in ("ttyUSB0", "ttyUSB1", "ttyUSB2", "ttyUSB3", "ttyUSB4"):
                (root / name).touch()
            (root / "ttyS0").touch()  # 온보드 UART 는 세지 않는다
            self.assertEqual(
                host_health.serial_port_count(str(root / "ttyUSB*")), 5
            )

    def test_missing_directory_is_zero(self):
        self.assertEqual(host_health.serial_port_count("/nonexistent/ttyUSB*"), 0)


class UsbDownstreamTest(unittest.TestCase):
    def test_root_hubs_and_interfaces_are_excluded(self):
        with TempTree() as root:
            for name in ("usb1", "usb2", "1-0:1.0", "2-0:1.0"):
                (root / name).mkdir()
            for name in ("1-1", "1-1.2", "1-1.2.3"):
                (root / name).mkdir()
            self.assertEqual(host_health.usb_downstream_count(str(root)), 3)

    def test_hub_failure_is_zero(self):
        """2026-08-20 21:50 .61: 루트 허브만 남고 다운스트림이 0이었다."""
        with TempTree() as root:
            for name in ("usb1", "usb2", "usb3", "1-0:1.0"):
                (root / name).mkdir()
            self.assertEqual(host_health.usb_downstream_count(str(root)), 0)

    def test_missing_directory_is_zero(self):
        self.assertEqual(host_health.usb_downstream_count("/nonexistent"), 0)


class WatchdogStatusTest(unittest.TestCase):
    def test_reads_counters_and_raw_latch(self):
        with TempTree() as root:
            (root / "urobot-watchdog.count").write_text("3\n")
            (root / "urobot-watchdog.rebinds").write_text("3\n")
            (root / "urobot-watchdog.gaveup").write_text("serial=absent\n")
            self.assertEqual(
                host_health.watchdog_status(str(root)),
                {
                    "watchdogRestarts": "3",
                    "watchdogRebinds": "3",
                    "watchdogGaveUp": "serial=absent",
                },
            )

    def test_unknown_latch_value_passes_through(self):
        """워치독이 새 분류를 추가해도 어댑터가 삼키면 안 된다."""
        with TempTree() as root:
            (root / "urobot-watchdog.gaveup").write_text("serial=weird\n")
            self.assertEqual(
                host_health.watchdog_status(str(root))["watchdogGaveUp"],
                "serial=weird",
            )

    def test_absent_files_yield_no_keys(self):
        with TempTree() as root:
            self.assertEqual(host_health.watchdog_status(str(root)), {})

    def test_garbage_counter_is_omitted(self):
        with TempTree() as root:
            (root / "urobot-watchdog.count").write_text("not-a-number\n")
            self.assertEqual(host_health.watchdog_status(str(root)), {})

    def test_non_utf8_bytes_do_not_raise_and_omit_key(self):
        """호스트가 죽는 도중 워치독이 쓰다 만 바이트는 디코드 실패한다.
        이를 예외로 내보내면 진단 수집이 죽으므로, 조용히 생략한다."""
        with TempTree() as root:
            # gaveup 에 UTF-8 로 디코드할 수 없는 바이트를 쓴다.
            (root / "urobot-watchdog.gaveup").write_bytes(b"serial=\xff\xfe\n")
            # 예외를 내보내지 않고, 해당 키를 생략해야 한다.
            self.assertEqual(host_health.watchdog_status(str(root)), {})

    def test_non_utf8_counter_does_not_raise_and_omits_key(self):
        """count 파일도 마찬가지로 처리한다."""
        with TempTree() as root:
            (root / "urobot-watchdog.count").write_bytes(b"\xff\xfe\n")
            self.assertEqual(host_health.watchdog_status(str(root)), {})


class TempTree:
    """tempfile.TemporaryDirectory 를 Path 로 돌려주는 얇은 래퍼."""

    def __enter__(self):
        import tempfile

        self._tmp = tempfile.TemporaryDirectory()
        return Path(self._tmp.name)

    def __exit__(self, *exc):
        self._tmp.cleanup()
        return False


if __name__ == "__main__":
    unittest.main()
