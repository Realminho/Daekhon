"""FMS 링크가 끊긴 동안 무엇을, 얼마나 오래 울리는가.

기존 동작은 grace 를 넘긴 순간 "FMS 와 끊겼습니다" 를 한 번 울리고 마는 것이었다.
자리를 비운 사이에 지나가면 아무도 못 듣고, 게다가 원인이 FMS 인지 이 로봇의
네트워크인지 구분이 없어 엉뚱한 담당이 불려 나왔다. 이 테스트들이 고정하는 것:

- 알림음은 링크가 돌아올 때까지 반복한다(정지 옵션과 무관).
- 게이트웨이까지 ping 이 안 닿으면 네트워크 알림음으로 바뀐다.
- 첫 ping 결과가 나오기 전에는 아무것도 울리지 않는다(문장이 중간에 갈리면
  둘 다 못 알아듣는다).
- 로봇 자체 결함(ERROR wav)은 여전히 알림음보다 앞선다.
"""

import asyncio

import adapter_jibot
from adapter_jibot import Adapter
from utils.net import default_gateway


MW = "disconnect-with-mw.mp3"
NET = "disconnect-with-network.mp3"


def make_adapter() -> Adapter:
    adapter = Adapter()
    settings = adapter.config.settings
    settings.mqtt_disconnect_sound = MW
    settings.network_disconnect_sound = NET
    settings.link_alert_replay_gap_sec = 3.0
    adapter.config.sound_settings.enabled = True
    # 실기 파일 유무와 무관하게 규칙만 본다. 파일 배포 여부는
    # test_sound_track_names 가 따로 지킨다.
    adapter._sound.has_track = lambda track: track in {MW, NET}
    return adapter


def test_no_alert_before_first_ping_result():
    """끊긴 직후 ping 결과가 없으면 조용하다 — 틀렸을 수 있는 문장부터 틀지 않는다."""
    adapter = make_adapter()
    adapter._link_alert_active = True
    adapter._gateway_reachable = None
    assert adapter._link_alert_track() is None


def test_gateway_alive_says_fms_lost():
    adapter = make_adapter()
    adapter._link_alert_active = True
    adapter._gateway_reachable = True
    assert adapter._link_alert_track() == MW


def test_gateway_dead_says_network_lost():
    adapter = make_adapter()
    adapter._link_alert_active = True
    adapter._gateway_reachable = False
    assert adapter._link_alert_track() == NET


def test_network_track_falls_back_to_mw_when_unset():
    """네트워크 알림음을 안 넣은 로봇도 끊김 자체는 알아야 한다."""
    adapter = make_adapter()
    adapter.config.settings.network_disconnect_sound = ""
    adapter._link_alert_active = True
    adapter._gateway_reachable = False
    assert adapter._link_alert_track() == MW


def test_alert_wins_over_state_sound():
    """상태음 판정에 들어가기 전에 알림음이 선택된다."""
    adapter = make_adapter()
    adapter._jibot_safety_if_fresh = lambda: None

    def _boom():
        raise AssertionError("상태음 판정까지 내려오면 안 된다")

    adapter._derive_amr_working_state = _boom
    adapter._link_alert_active = True
    adapter._gateway_reachable = False
    assert adapter._resolve_sound_track() == NET


def test_error_wav_still_wins_over_alert():
    """로봇 자체 결함은 여전히 먼저다 — 네트워크 문장에 레이저 결함이 묻히면 안 된다."""
    adapter = make_adapter()
    adapter._jibot_safety_if_fresh = lambda: {"system_error_code": 504}
    adapter._sound.has_track = lambda track: track in {MW, NET, "ERROR0504.wav"}
    adapter._link_alert_active = True
    adapter._gateway_reachable = False
    assert adapter._resolve_sound_track() == "ERROR0504.wav"


def test_alert_repeats_with_a_gap_until_the_link_returns():
    """무한 반복 + 문장 사이 쉼. 쉼이 0이면 5초 문장이 붙어 나와 못 알아듣는다."""
    adapter = make_adapter()
    adapter._jibot_safety_if_fresh = lambda: None
    adapter._sound.play = lambda *args, **kwargs: None
    adapter._sound.set_volume = lambda *args, **kwargs: None
    adapter._link_alert_active = True
    adapter._gateway_reachable = False

    adapter._update_sound_for_working_state()
    track, gap, loop, repeat = adapter._sound_request
    assert track == NET
    assert gap == 3.0            # link_alert_replay_gap_sec
    assert loop is True
    assert repeat == 0           # 0 = 멈출 때까지


def test_gap_survives_a_ping_flip_inside_one_cycle():
    """트랙을 고른 뒤 ping 결과가 뒤집혀도 전용 쉼은 유지된다.

    쉼 판정이 "지금 고른 알림음" 을 다시 계산해 비교하면 여기서 0.0 이 나오고,
    5초짜리 문장이 쉼 없이 이어 붙는 원래 문제로 돌아간다.
    """
    adapter = make_adapter()
    adapter._link_alert_active = True
    adapter._gateway_reachable = False
    track = adapter._link_alert_track()
    assert track == NET
    adapter._gateway_reachable = True  # probe 스레드가 이 사이에 갱신한 상황
    assert adapter._resolve_sound_replay_gap(track) == 3.0


def test_reconnect_clears_the_alert():
    adapter = make_adapter()
    adapter._link_alert_active = True
    adapter._gateway_reachable = False
    adapter._stop_link_alert()
    assert adapter._link_alert_active is False
    assert adapter._link_alert_track() is None


def test_probe_uses_configured_host_and_reports_unmeasurable_as_none(monkeypatch):
    adapter = make_adapter()
    adapter.config.settings.gateway_ping_host = "10.0.0.1"
    calls = []

    def fake_ping(host, timeout_sec):
        calls.append((host, timeout_sec))
        return None  # ping 바이너리 없음 등 — 측정 불가

    monkeypatch.setattr(adapter_jibot, "ping", fake_ping)
    assert adapter._probe_gateway_once() is None
    assert calls == [("10.0.0.1", adapter.config.settings.gateway_ping_timeout_sec)]

    # 측정 불가는 "네트워크 끊김"이 아니다 — 예전대로 FMS 알림음만 나간다.
    adapter._link_alert_active = True
    adapter._gateway_reachable = adapter._probe_gateway_once()
    assert adapter._link_alert_track() is None


def test_probe_falls_back_to_default_gateway(monkeypatch):
    adapter = make_adapter()
    adapter.config.settings.gateway_ping_host = ""
    monkeypatch.setattr(adapter_jibot, "default_gateway", lambda: "192.168.0.1")
    monkeypatch.setattr(adapter_jibot, "ping", lambda host, timeout_sec: host == "192.168.0.1")
    assert adapter._probe_gateway_once() is True


def test_probe_without_a_gateway_is_unmeasurable(monkeypatch):
    """맥 개발기처럼 /proc/net/route 가 없는 환경. ping 을 아예 부르지 않는다."""
    adapter = make_adapter()
    adapter.config.settings.gateway_ping_host = ""
    monkeypatch.setattr(adapter_jibot, "default_gateway", lambda: None)

    def _boom(*args, **kwargs):
        raise AssertionError("게이트웨이를 모르면 ping 하지 않는다")

    monkeypatch.setattr(adapter_jibot, "ping", _boom)
    assert adapter._probe_gateway_once() is None


def test_probe_loop_switches_track_when_the_gateway_drops(monkeypatch):
    """브로커만 죽었다가 그 사이 AP 까지 나가는 전이. 알림음이 따라 바뀌어야 한다."""
    results = [True, False]
    monkeypatch.setattr(adapter_jibot, "default_gateway", lambda: "192.168.0.1")
    monkeypatch.setattr(
        adapter_jibot, "ping", lambda host, timeout_sec: results.pop(0) if results else False
    )

    async def scenario():
        adapter = make_adapter()
        adapter.config.settings.gateway_ping_interval_sec = 0.01
        adapter._loop = asyncio.get_running_loop()
        adapter._link_alert_active = True
        adapter._start_gateway_probe()
        # ping 은 executor 스레드에서 돌아 첫 판정만으로도 스레드 기동 시간이 든다.
        # 두 번째 결과까지 넉넉히 기다린다.
        for _ in range(100):
            await asyncio.sleep(0.01)
            if adapter._gateway_reachable is False:
                break
        assert adapter._link_alert_track() == NET
        adapter._stop_link_alert()
        await asyncio.sleep(0)

    asyncio.run(scenario())


def test_default_gateway_reads_proc_net_route(tmp_path):
    route = tmp_path / "route"
    route.write_text(
        "Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\n"
        # 기본 경로가 아닌 줄(on-link 서브넷)은 건너뛴다.
        "wlan0\t0000A8C0\t00000000\t0001\t0\t0\t600\t00FFFFFF\n"
        "wlan0\t00000000\t0102A8C0\t0003\t0\t0\t600\t00000000\n",
        encoding="utf-8",
    )
    assert default_gateway(str(route)) == "192.168.2.1"


def test_default_gateway_missing_file_is_none(tmp_path):
    assert default_gateway(str(tmp_path / "nope")) is None
