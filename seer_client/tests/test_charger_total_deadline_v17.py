"""A fragmented response must not reset the charger operation's total budget."""
from types import SimpleNamespace
import socket

import pytest

from seer_client import charger_app_manual as app


class SlowSocket:
    def __init__(self, clock):
        self.clock, self.timeout, self.received, self.sent = clock, None, 0, []

    def settimeout(self, value):
        self.timeout = value

    def recv(self, count):
        if self.timeout < .1:
            self.clock.now += self.timeout
            raise socket.timeout('fragment did not arrive in remaining time')
        self.clock.now += .1
        self.received += 1
        return b'x'

    def sendall(self, data):
        self.sent.append(data)


def test_fragmented_reads_share_one_absolute_deadline(monkeypatch):
    clock = SimpleNamespace(now=0.)
    monkeypatch.setattr(app.time, 'monotonic', lambda: clock.now)
    wire = SlowSocket(clock)
    bounded = app._DeadlineSocket(wire, deadline=.25)
    bounded.settimeout(10.)
    with pytest.raises(ConnectionError, match='timeout'):
        app._read_exact(bounded, 5)
    assert clock.now == pytest.approx(.25)
    assert wire.received == 2


def test_expired_budget_prevents_a_late_start_write(monkeypatch):
    clock = SimpleNamespace(now=0.)
    monkeypatch.setattr(app.time, 'monotonic', lambda: clock.now)
    wire = SlowSocket(clock)
    bounded = app._DeadlineSocket(wire, deadline=3.)
    bounded.settimeout(3.)
    clock.now = 3.01
    with pytest.raises(socket.timeout, match='total operation'):
        bounded.sendall(b'START')
    assert not wire.sent


@pytest.mark.parametrize('budget', [0., -1., float('nan'), float('inf')])
def test_invalid_total_budgets_fail_before_network(monkeypatch, budget):
    calls = []
    monkeypatch.setattr(app.socket, 'create_connection', lambda *a, **kw: calls.append((a, kw)))
    with pytest.raises(ValueError, match='total_timeout_s'):
        app.read_charger_app_status('192.168.1.5', total_timeout_s=budget)
    with pytest.raises(ValueError, match='total_timeout_s'):
        app.send_charger_control('192.168.1.5', 'start_charge', total_timeout_s=budget)
    assert not calls


def test_connect_wait_consumes_the_same_budget(monkeypatch):
    clock = SimpleNamespace(now=1.)
    monkeypatch.setattr(app.time, 'monotonic', lambda: clock.now)
    deadline = app._operation_deadline(3.)
    clock.now = 3.6
    assert app._remaining_timeout(10., deadline) == pytest.approx(.4)
    clock.now = 4.01
    with pytest.raises(socket.timeout):
        app._remaining_timeout(10., deadline)
