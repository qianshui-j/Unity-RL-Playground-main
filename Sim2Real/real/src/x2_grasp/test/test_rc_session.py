from types import SimpleNamespace as NS
import pytest
from x2_grasp import rc_session as module


@pytest.fixture
def rc(monkeypatch):
    state = NS(running=True, events=[], fail_stop=False)
    class App:
        def __init__(self, host): pass
        def status(self): return state.running
        def set_running(self, running):
            state.events.append(running)
            state.running = running
            if not running and state.fail_stop: raise RuntimeError('stop reply lost')
    class Guard:
        def __init__(self, *args, **kwargs):
            assert kwargs['start_new_session']
            self.stdout = NS(readline=lambda: 'READY\n')
            self.stdin = NS(close=lambda: App('').set_running(True))
        def wait(self, **kwargs): return 0
        def poll(self): return None
    monkeypatch.setattr(module, 'RcApp', App)
    monkeypatch.setattr(module.subprocess, 'Popen', Guard)
    monkeypatch.setattr(module.select, 'select', lambda *args: ([1], [], []))
    return state


@pytest.mark.parametrize('fail', [False, True])
def test_rc_is_restored_on_success_and_movement_exception(rc, fail):
    try:
        with module.RcSession('host', 300, lambda _: None) as lease:
            assert not rc.running
            lease.check()
            if fail: raise RuntimeError('movement failed')
    except RuntimeError:
        assert fail
    assert rc.running and rc.events == [False, True]


def test_ambiguous_stop_reply_also_restores_rc(rc):
    rc.fail_stop = True
    with pytest.raises(RuntimeError, match='reply lost'):
        with module.RcSession('host', 300, lambda _: None): pytest.fail('must not move')
    assert rc.running and rc.events == [False, True]


def test_already_stopped_rc_is_preserved(rc):
    rc.running = False
    with module.RcSession('host', 300, lambda _: None): pass
    assert not rc.running and rc.events == []


def test_watchdog_eof_or_deadline_restores_without_parent(rc):
    rc.running = False
    module.restore_watchdog('host', 300)
    assert rc.running and rc.events == [True]


def test_lost_em_reply_uses_readback_without_replaying_post(monkeypatch):
    app = module.RcApp('127.0.0.1')
    states = iter([True, False])
    monkeypatch.setattr(app, 'status', lambda: next(states))
    requests = []
    def timeout(request, timeout):
        requests.append((request, timeout))
        raise TimeoutError('reply lost after EM stopped the app')
    monkeypatch.setattr(module.urllib.request, 'urlopen', timeout)
    app.set_running(False)
    assert len(requests) == 1 and requests[0][1] == 10


def test_already_running_app_is_not_started_twice(monkeypatch):
    app = module.RcApp('127.0.0.1')
    monkeypatch.setattr(app, 'status', lambda: True)
    monkeypatch.setattr(module.urllib.request, 'urlopen', lambda *a, **k: pytest.fail('duplicate start'))
    app.set_running(True)
