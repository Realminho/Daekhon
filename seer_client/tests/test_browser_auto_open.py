from __future__ import annotations

import sys
from pathlib import Path
from unittest import mock

SEER_CLIENT_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = SEER_CLIENT_ROOT.parent
for source in (SEER_CLIENT_ROOT / "src", REPO_ROOT / "adaptor"):
    if str(source) not in sys.path:
        sys.path.insert(0, str(source))

from seer_client.webui import _browser_url, _open_or_reuse_browser


class _Seen:
    def __init__(self, value: bool) -> None:
        self.value = value

    def wait(self, timeout: float) -> bool:
        assert timeout >= 0
        return self.value


class _Web:
    port = 9010

    def __init__(self, seen: bool) -> None:
        self._seer_browser_seen = _Seen(seen)


def test_browser_url_uses_loopback_for_all_interfaces():
    assert _browser_url("0.0.0.0", 9010) == "http://127.0.0.1:9010/"


def test_existing_webui_tab_is_reused_without_opening_duplicate():
    web = _Web(True)
    with mock.patch("seer_client.webui.webbrowser.open") as opener:
        assert _open_or_reuse_browser(web, "127.0.0.1", wait_for_existing_sec=0.0)
        opener.assert_not_called()


def test_browser_is_opened_when_no_existing_webui_tab_answers():
    web = _Web(False)
    with mock.patch("seer_client.webui.webbrowser.open", return_value=True) as opener:
        assert _open_or_reuse_browser(web, "127.0.0.1", wait_for_existing_sec=0.0)
        opener.assert_called_once_with("http://127.0.0.1:9010/", new=0, autoraise=True)



def test_preserve_live_soc_for_restart_uses_monitor_value():
    from types import SimpleNamespace
    from seer_client.webui import _preserve_live_soc_for_restart

    class Web:
        def _monitor_snapshot(self, key):
            assert key == "seer:R1"
            return SimpleNamespace(battery_soc=86.0)

    member = SimpleNamespace(restart_battery_soc=None)
    assert _preserve_live_soc_for_restart(Web(), "seer:R1", member) == 86.0
    assert member.restart_battery_soc == 86.0
