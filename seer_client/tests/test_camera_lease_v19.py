"""Camera lease regressions using local metadata only; no camera is opened."""
from __future__ import annotations

import asyncio
from concurrent.futures import ThreadPoolExecutor
import ctypes
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from seer_client.docking_action import CameraBusyError, CameraLease
from seer_client.runtime_mailbox import runtime_file_lock


def lease(path: Path, token: str, *, mode: str = "LIVE", pid: int | None = None) -> CameraLease:
    return CameraLease(path, token, {
        "schema": 1, "token": token, "pid": os.getpid() if pid is None else pid,
        "robot_ip": "local-test", "action_id": token, "run_mode": mode,
        "camera_key": "test-only", "created_at": time.time(),
    })


class CameraLeaseMetadataV19Tests(unittest.TestCase):
    def test_live_same_process_owner_requires_explicit_release(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            first, second = lease(path, "preview", mode="PREVIEW"), lease(path, "live")
            first.acquire()
            original = path.read_bytes()
            with self.assertRaisesRegex(CameraBusyError, "mode=PREVIEW.*action=preview"):
                second.acquire()
            self.assertEqual(path.read_bytes(), original)
            self.assertFalse(second.acquired)
            first.release()
            second.acquire()
            self.assertEqual(json.loads(path.read_text())["token"], "live")
            second.release()
            self.assertFalse(path.exists())

    def test_release_does_not_remove_replacement_owner(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            old, replacement = lease(path, "old"), lease(path, "replacement")
            old.acquire()
            with runtime_file_lock(path):
                path.write_text(json.dumps(replacement.owner), encoding="utf-8")
            old.release()
            self.assertFalse(old.acquired)
            self.assertEqual(json.loads(path.read_text())["token"], "replacement")

    def test_confirmed_dead_owner_is_reclaimed_without_extra_wait(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            dead = lease(path, "dead", pid=424242)
            path.write_text(json.dumps(dead.owner), encoding="utf-8")
            new = lease(path, "new")
            with patch.object(CameraLease, "_pid_alive", return_value=False) as check:
                new.acquire()
            check.assert_called_once_with(424242)
            self.assertTrue(new.acquired)
            self.assertEqual(json.loads(path.read_text())["token"], "new")
            new.release()

    def test_unknown_or_incomplete_metadata_is_never_stolen(self):
        valid = lease(Path("unused"), "owner", pid=424242).owner
        malformed = ["", "{", "null", "[]", "{}", "[1,2]",
                     json.dumps({**valid, "schema": 2}),
                     json.dumps({**valid, "pid": 0}),
                     json.dumps({**valid, "pid": True}),
                     json.dumps({**valid, "pid": "424242"}),
                     json.dumps({**valid, "token": ""}),
                     json.dumps({**valid, "created_at": float("nan")}),
                     json.dumps({**valid, "created_at": 10 ** 400}),
                     json.dumps({key: value for key, value in valid.items() if key != "pid"}),
                     json.dumps({key: value for key, value in valid.items() if key != "created_at"})]
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            for content in malformed:
                with self.subTest(content=content):
                    path.write_text(content, encoding="utf-8")
                    new = lease(path, "new")
                    with patch.object(CameraLease, "_pid_alive") as check:
                        with self.assertRaises(CameraBusyError):
                            new.acquire()
                    check.assert_not_called()
                    self.assertFalse(new.acquired)
                    self.assertEqual(path.read_text(encoding="utf-8"), content)

    def test_simultaneous_dead_owner_recovery_has_exactly_one_winner(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            path.write_text(json.dumps(lease(path, "dead", pid=424242).owner), encoding="utf-8")
            contenders = [lease(path, "one"), lease(path, "two")]
            barrier = threading.Barrier(2)

            def attempt(item):
                barrier.wait(timeout=1)
                try:
                    item.acquire()
                    return "acquired"
                except CameraBusyError:
                    return "busy"

            with patch.object(CameraLease, "_pid_alive", side_effect=lambda pid: pid != 424242):
                with ThreadPoolExecutor(max_workers=2) as executor:
                    results = list(executor.map(attempt, contenders))
            self.assertCountEqual(results, ["acquired", "busy"])
            winner = next(item for item in contenders if item.acquired)
            self.assertEqual(json.loads(path.read_text())["token"], winner.token)
            winner.release()

    def test_os_metadata_lock_blocks_create_without_modifying_file(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            ready, unlock = threading.Event(), threading.Event()

            def hold():
                with runtime_file_lock(path):
                    ready.set()
                    unlock.wait(timeout=1)

            worker = threading.Thread(target=hold)
            worker.start()
            try:
                self.assertTrue(ready.wait(timeout=1))
                new = lease(path, "new")
                with self.assertRaisesRegex(CameraBusyError, "metadata is busy"):
                    new.acquire()
                self.assertFalse(path.exists())
            finally:
                unlock.set()
                worker.join(timeout=1)
            new.acquire()
            new.release()

    def test_release_retries_brief_lock_contention(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            current = lease(path, "current")
            current.acquire()
            ready = threading.Event()

            def hold():
                with runtime_file_lock(path):
                    ready.set()
                    time.sleep(0.06)

            worker = threading.Thread(target=hold)
            worker.start()
            self.assertTrue(ready.wait(timeout=1))
            current.release()
            worker.join(timeout=1)
            self.assertFalse(current.acquired)
            self.assertFalse(path.exists())

    def test_release_preserves_ownership_if_lock_timeout_prevents_release(self):
        from seer_client.runtime_mailbox import RuntimeMailboxBusy

        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            current = lease(path, "current")
            current.acquire()
            with patch("seer_client.runtime_mailbox.runtime_file_lock", side_effect=RuntimeMailboxBusy("held")):
                with self.assertRaisesRegex(CameraBusyError, "busy during release"):
                    current.release()
            self.assertTrue(current.acquired)
            self.assertEqual(json.loads(path.read_text())["token"], "current")
            current.release()

    @unittest.skipUnless(os.name == "nt", "Windows process-inspection error semantics")
    def test_real_windows_process_exit_is_detected_for_stale_recovery(self):
        with subprocess.Popen([sys.executable, "-c", "pass"],
                              stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL) as process:
            dead_pid = process.pid
            process.wait(timeout=5)
        self.assertFalse(CameraLease._pid_alive(dead_pid))

    @unittest.skipUnless(os.name == "nt", "Windows process-inspection error semantics")
    def test_windows_process_inspection_only_reclaims_definite_dead_pid(self):
        class Function:
            def __init__(self, result):
                self.result = result

            def __call__(self, *args):
                return self.result

        pid = os.getpid() + 100000
        for handle, last_error, wait_result, expected in [
            (0, 5, 0, True),       # Access denied: potentially live owner.
            (0, 0, 0, True),       # Unknown failure: potentially live owner.
            (0, 87, 0, False),     # No process for this PID.
            (123, 0, 258, True),   # Existing live process.
            (123, 0, 0, False),    # Confirmed exited process.
            (123, 0, 0xFFFFFFFF, True),  # Wait failed: potentially live owner.
        ]:
            with self.subTest(handle=handle, error=last_error, wait=wait_result):
                kernel32 = SimpleNamespace(OpenProcess=Function(handle),
                                           WaitForSingleObject=Function(wait_result),
                                           CloseHandle=Function(1))
                with patch.object(ctypes, "WinDLL", return_value=kernel32):
                    with patch.object(ctypes, "get_last_error", return_value=last_error):
                        self.assertEqual(CameraLease._pid_alive(pid), expected)


class CameraLeaseAsyncV19Tests(unittest.IsolatedAsyncioTestCase):
    async def test_cancelled_waiter_cannot_acquire_later(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            owner, waiter = lease(path, "preview", mode="PREVIEW"), lease(path, "live")
            owner.acquire()
            with patch("asyncio.to_thread", side_effect=AssertionError("lease must not start a worker thread")):
                waiting = asyncio.create_task(waiter.acquire_async(wait_timeout_s=0.4, poll_interval_s=0.02))
                await asyncio.sleep(0.04)
                self.assertFalse(waiting.done())
                waiting.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await waiting
                owner.release()
                await asyncio.sleep(0.1)
            self.assertFalse(waiter.acquired)
            self.assertFalse(path.exists())
            successor = lease(path, "successor")
            successor.acquire()
            successor.release()

    async def test_async_waiter_takes_over_only_after_owner_releases(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            owner, waiter = lease(path, "preview", mode="PREVIEW"), lease(path, "live")
            owner.acquire()
            waiting = asyncio.create_task(waiter.acquire_async(wait_timeout_s=0.5, poll_interval_s=0.02))
            await asyncio.sleep(0.04)
            self.assertEqual(json.loads(path.read_text())["token"], owner.token)
            owner.release()
            await asyncio.wait_for(waiting, timeout=0.4)
            self.assertTrue(waiter.acquired)
            self.assertEqual(json.loads(path.read_text())["token"], waiter.token)
            waiter.release()

    async def test_async_timeout_preserves_live_owner(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            owner, waiter = lease(path, "preview", mode="PREVIEW"), lease(path, "live")
            owner.acquire()
            original = path.read_bytes()
            with self.assertRaises(CameraBusyError):
                await waiter.acquire_async(wait_timeout_s=0.04, poll_interval_s=0.02)
            self.assertEqual(path.read_bytes(), original)
            self.assertFalse(waiter.acquired)
            owner.release()

    async def test_async_uncontended_acquire_completes_without_suspending(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "camera.lease.json"
            current = lease(path, "current")
            with patch("asyncio.sleep", side_effect=AssertionError("successful acquire must hand off ownership immediately")):
                await current.acquire_async(wait_timeout_s=0.5)
            self.assertTrue(current.acquired)
            current.release()


if __name__ == "__main__":
    unittest.main()
