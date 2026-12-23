"""기본 게이트웨이 주소 조회와 ICMP ping.

FMS(MQTT) 링크가 끊겼을 때 "FMS 만 죽었는지" 와 "이 로봇의 네트워크 자체가
끊겼는지" 를 가르는 데 쓴다. 현장 조치가 서로 다르다 — 앞은 서버/브로커 담당이고
뒤는 AP·랜 담당이라, 같은 알림음으로 뭉뚱그리면 엉뚱한 사람이 불려 나온다.

판정 불가(게이트웨이를 못 찾음, ping 바이너리 없음)는 실패가 아니라 ``None`` 이다.
못 재는 것을 "끊김" 으로 몰면 네트워크가 멀쩡한 현장에서 오경보가 난다.
"""

import subprocess
from typing import Optional

# /proc/net/route 의 Flags 비트. RTF_UP 없이 남아 있는 줄과 on-link(게이트웨이
# 없는) 기본 경로를 걸러내는 데 쓴다.
_RTF_UP = 0x1
_RTF_GATEWAY = 0x2


def default_gateway(route_path: str = "/proc/net/route") -> Optional[str]:
    """기본 경로(0.0.0.0/0)의 게이트웨이 IPv4 주소. 없으면 ``None``.

    로봇 보드는 리눅스라 /proc/net/route 로 충분하다. 맥(개발 장비)에는 이 파일이
    없어 ``None`` 이 나오고, 호출부는 그때 ping 을 건너뛰어 기존 동작(FMS 끊김
    알림음)을 그대로 유지한다.

    ponytail: 기본 경로가 여러 개면 첫 줄을 쓴다. 유선/무선을 동시에 물린 로봇이
    생기면 metric 이 가장 낮은 줄을 고르도록 올린다.
    """
    try:
        with open(route_path, "r", encoding="utf-8") as fp:
            lines = fp.read().splitlines()
    except OSError:
        return None

    for line in lines[1:]:
        fields = line.split()
        if len(fields) < 4 or fields[1] != "00000000":
            continue
        try:
            gateway = int(fields[2], 16)
            flags = int(fields[3], 16)
        except ValueError:
            continue
        if not flags & _RTF_UP or not flags & _RTF_GATEWAY or gateway == 0:
            continue
        # /proc/net/route 의 주소는 리틀엔디안 hex 다: 0102A8C0 -> 192.168.2.1
        return ".".join(str((gateway >> shift) & 0xFF) for shift in (0, 8, 16, 24))
    return None


def ping(host: str, timeout_sec: float = 1.0) -> Optional[bool]:
    """``host`` 에 ICMP 1회. 도달 True, 무응답 False, 측정 불가 ``None``.

    ping 바이너리가 없거나 실행 자체가 실패한 경우는 ``None`` 이다. 그때는 네트워크
    상태를 모르는 것이지 끊긴 것이 아니다.

    ``-W`` 는 리눅스에서 초 단위라 1초 미만을 표현할 수 없다. 최소 1초로 올린다.
    """
    if not host:
        return None
    wait = max(1, int(round(timeout_sec)))
    try:
        completed = subprocess.run(
            ["ping", "-c", "1", "-W", str(wait), host],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=wait + 2,
        )
    except subprocess.TimeoutExpired:
        # ping 이 자기 -W 를 넘겨 매달렸다. 응답이 없다는 뜻이므로 실패로 센다.
        return False
    except Exception:  # noqa: BLE001 - 알림음 경로가 예외로 죽지 않게 한다
        return None
    return completed.returncode == 0
