"""호스트 수준 진단 — 7273 이 죽었을 때 "왜"와 "무엇을 하면 되는지"를 모은다.

이 모듈이 읽는 것은 전부 **어댑터가 도는 호스트**의 상태다. 담당 로봇이 그
호스트가 아니면 진단이 엉뚱한 기계를 가리키므로, is_local_vehicle() 게이트를
통과한 경우에만 쓴다(설계 문서 3.3절).

경로를 인자로 받는 이유: scripts/test-urobot-watchdog.sh 가 RUN_DIR/SERIAL_GLOB 을
주입하는 것과 같은 방식으로, 가짜 sysfs//run 을 만들어 단위 테스트하기 위해서다.
"""
import glob
import os
import re
import socket
import subprocess
import time
from typing import Callable, Dict, Optional

_LOOPBACK = {"127.0.0.1", "localhost", "::1"}

# 루트 허브(usb1)와 인터페이스(1-0:1.0)는 실제 장치가 아니다. 2026-08-20 .61 의
# 고장은 "루트 허브만 남고 나머지가 0" 이었으므로 이 구분이 곧 판정이다.
_ROOT_HUB_RE = re.compile(r"^usb\d+$")


def is_local_vehicle(robot_ip: Optional[str]) -> bool:
    """robot_ip 가 이 호스트의 주소이면 True.

    미설정("")을 로컬로 보지 않는다. config.py 의 기본값이 ""이고 체크인된
    robots.hcl 의 두 로봇은 vehicle_ip 가 주석 처리돼 있어 빈 값이 흔한데,
    이를 온보드로 간주하면 설정이 빠진 원격 배포에서 남의 호스트를 재부팅한다.
    """
    if not robot_ip:
        return False
    ip = str(robot_ip).strip()
    if not ip:
        return False
    if ip in _LOOPBACK:
        return True
    # 인터페이스 목록을 훑는 대신 bind 를 시도한다. 추가 의존성 없이 IPv4/IPv6 를
    # 함께 덮고, "이 호스트에 붙어 있는 주소인가"라는 질문에 커널이 직접 답한다.
    for family in (socket.AF_INET, socket.AF_INET6):
        try:
            with socket.socket(family, socket.SOCK_DGRAM) as sock:
                sock.bind((ip, 0))
                return True
        except OSError:
            continue
    return False


def serial_port_count(serial_glob: str = "/dev/ttyUSB*") -> int:
    """MCU/라이다 링크가 실려 있는 USB 시리얼 포트 개수."""
    try:
        return len(glob.glob(serial_glob))
    except OSError:
        return 0


def usb_downstream_count(usb_dir: str = "/sys/bus/usb/devices") -> int:
    """루트 허브와 인터페이스를 제외한 실제 USB 장치 개수."""
    try:
        names = os.listdir(usb_dir)
    except OSError:
        return 0
    return sum(
        1 for name in names if ":" not in name and not _ROOT_HUB_RE.match(name)
    )


def _read_int(path: str) -> Optional[str]:
    try:
        with open(path, "r") as handle:
            raw = handle.read().strip()
    except (OSError, ValueError):
        # UnicodeDecodeError 는 ValueError 의 서브클래스다(OSError 아님).
        # 호스트가 죽는 도중 워치독이 쓰다 만 바이트가 남으면 디코드 실패하는데,
        # 이것이 바로 진단이 필요한 상황이므로 조용히 생략한다.
        return None
    return raw if raw.isdigit() else None


def watchdog_status(run_dir: str = "/run") -> Dict[str, str]:
    """urobot-watchdog 이 남긴 상태를 errorReferences 용 문자열로 읽는다.

    gaveup 내용은 워치독의 진단 그 자체다(serial=absent | serial=present).
    판정을 여기서 다시 하지 않고 **원문 그대로** 싣는다 — 판정 로직이 두 곳에
    있으면 워치독이 바뀔 때 조용히 어긋난다.
    """
    out: Dict[str, str] = {}
    restarts = _read_int(os.path.join(run_dir, "urobot-watchdog.count"))
    if restarts is not None:
        out["watchdogRestarts"] = restarts
    rebinds = _read_int(os.path.join(run_dir, "urobot-watchdog.rebinds"))
    if rebinds is not None:
        out["watchdogRebinds"] = rebinds
    try:
        with open(os.path.join(run_dir, "urobot-watchdog.gaveup"), "r") as handle:
            latch = handle.read().strip()
    except (OSError, ValueError):
        # UnicodeDecodeError 는 ValueError 의 서브클래스다(OSError 아님).
        # 호스트가 죽는 도중 워치독이 쓰다 만 바이트가 남으면 디코드 실패하는데,
        # 이것이 바로 진단이 필요한 상황이므로 조용히 생략한다.
        latch = ""
    if latch:
        out["watchdogGaveUp"] = latch
    return out

REBOOT_TTL_SEC = 60.0
_reboot_cache: Dict[str, float] = {}   # {"value": 0.0|1.0, "at": monotonic}


def _busctl_can_reboot() -> str:
    """logind 에 CanReboot 을 묻고 yes|no|challenge|na 중 하나를 돌려준다.

    폴킷 백엔드가 .rules 인지 .pkla 인지 알 필요가 없다는 것이 이 방식의 요점이다
    (설계 문서 5절). 파일 존재로 판정하면 구버전 폴킷 호스트에서 틀린다.
    """
    try:
        proc = subprocess.run(
            [
                "busctl", "call", "org.freedesktop.login1",
                "/org/freedesktop/login1",
                "org.freedesktop.login1.Manager", "CanReboot",
            ],
            capture_output=True, text=True, timeout=5,
        )
    except (OSError, subprocess.SubprocessError):
        return ""
    if proc.returncode != 0:
        return ""
    # 출력은 `s "yes"` 형태다.
    parts = proc.stdout.strip().split('"')
    return parts[1] if len(parts) >= 2 else ""


def invalidate_reboot_available() -> None:
    """다음 호출에서 반드시 다시 묻게 한다. 재부팅이 권한 문제로 실패하면 부른다."""
    _reboot_cache.clear()


def reboot_available(
    probe: Optional[Callable[[], str]] = None,
    now: Optional[Callable[[], float]] = None,
) -> bool:
    """이 서비스 사용자가 호스트를 재부팅할 권한이 있는지.

    `now` 는 monotonic 시계여야 한다. _reboot_cache 는 모듈 전역이고 내부 "at"은
    첫 호출의 시계로 찍힌다. 이후 호출에서 다른 시계(예: 가짜 clock)를 쓰면
    델타가 음수가 되는데, 음수는 < REBOOT_TTL_SEC 를 만족해 캐시 히트로 잘못 읽힌다.
    게다가 히트는 "at"을 갱신하지 않아 낡은 값이 영구 고착되므로, 0 <= age 조건을 넣어
    음수 델타를 캐시 무효로 처리해야 한다 — invalidate_reboot_available() 까지
    풀리지 않는다.
    """
    clock = now or time.monotonic
    ask = probe or _busctl_can_reboot
    stamp = clock()
    age = stamp - _reboot_cache["at"] if _reboot_cache else None
    if age is not None and 0 <= age < REBOOT_TTL_SEC:
        return bool(_reboot_cache["value"])
    try:
        answer = ask()
    except Exception:
        answer = ""
    value = 1.0 if str(answer).strip().lower() == "yes" else 0.0
    _reboot_cache["value"] = value
    _reboot_cache["at"] = stamp
    return bool(value)


DIAGNOSE_TTL_SEC = 3.0
_diagnose_cache: Dict[str, object] = {}   # {"key": str, "value": dict, "at": float}


def invalidate_diagnose() -> None:
    """다음 호출에서 반드시 다시 진단하게 한다."""
    _diagnose_cache.clear()


def diagnose(
    robot_ip: Optional[str],
    *,
    run_dir: str = "/run",
    serial_glob: str = "/dev/ttyUSB*",
    usb_dir: str = "/sys/bus/usb/devices",
    reboot_probe: Optional[Callable[[], str]] = None,
    now: Optional[Callable[[], float]] = None,
) -> Dict[str, str]:
    """errorReferences 에 실을 진단 문자열을 모은다.

    링크가 정상이면 _refresh_jibot_connection_errors 가 조기 반환하므로 이 함수는
    장애 중에만 돈다. 그래도 CPU 가 마르는 보드라(2026-08-20 .61 load 6~10) 몇 초
    캐시를 둔다.

    예외를 밖으로 내보내지 않는다 — 진단 실패가 상태 발행을 막으면 안 된다.
    """
    clock = now or time.monotonic
    stamp = clock()
    key = str(robot_ip or "")
    age = stamp - float(_diagnose_cache.get("at", 0.0)) if _diagnose_cache else None
    # 모듈 전역 캐시 + 호출부마다 주입 가능한 now → 시계 도메인이 섞이면 음수 델타가
    # 히트로 읽히고, 히트는 at 을 갱신하지 않아 영구 고착된다.
    if (
        age is not None
        and 0 <= age < DIAGNOSE_TTL_SEC
        and _diagnose_cache.get("key") == key
    ):
        return dict(_diagnose_cache["value"])  # type: ignore[arg-type]

    out: Dict[str, str] = {}
    try:
        if is_local_vehicle(robot_ip):
            out["serialPorts"] = str(serial_port_count(serial_glob))
            out["usbDownstream"] = str(usb_downstream_count(usb_dir))
            out.update(watchdog_status(run_dir))
            if "watchdogGaveUp" not in out:
                # 워치독이 아직 재시작/재바인드를 쓰고 있다. 사람이 낄 자리가 아니다.
                out["remedy"] = "none"
            elif reboot_available(probe=reboot_probe, now=now):
                out["remedy"] = "hostReboot"
            else:
                out["remedy"] = "manualPowerCycle"
    except Exception:
        out = {}

    _diagnose_cache["key"] = key
    _diagnose_cache["value"] = dict(out)
    _diagnose_cache["at"] = stamp
    return out
