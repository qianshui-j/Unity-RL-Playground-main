"""Temporarily release official RC input and independently restore its app.

The detached watchdog owns restoration, including on parent death. It never
changes MC source priorities and uses only the official motion-board EM API.
"""
import json
import select
import subprocess
import sys
import time
import urllib.request


class RcApp:
    def __init__(self, host):
        # Accept an IP/hostname, not arbitrary paths, credentials or URLs.
        if not host or any(c not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-:" for c in host):
            raise ValueError("Invalid rc_em_host")
        self.base = "http://" + host + ":50080/json/"

    def status(self):
        with urllib.request.urlopen(self.base + "get_all_apps_info", timeout=3) as reply:
            value = json.load(reply)["data"]["rc"]["status"]
        if value.startswith("Running"):
            return True
        if value == "Idel":  # Spelling used by the installed official EM.
            return False
        raise RuntimeError("Unknown official RC state: " + value)

    def set_running(self, running):
        if self.status() == running:
            return
        action = "start_app" if running else "stop_app"
        request = urllib.request.Request(self.base + action, data=b'{"app_name":"rc"}',
                                         headers={"Content-Type": "application/json"})
        error = None
        try:
            # EM stop/start may take several seconds. A timed-out reply does
            # not imply the operation failed; read back instead of replaying.
            with urllib.request.urlopen(request, timeout=10) as reply:
                response = json.load(reply)
            if response.get("status") != "success":
                error = RuntimeError("Official RC app command rejected: " + str(response))
        except OSError as exc:
            error = exc
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            try:
                if self.status() == running:
                    return
            except OSError as exc:
                error = exc
            time.sleep(.2)
        raise TimeoutError("Official RC app state not confirmed") from error


class RcSession:
    def __init__(self, host, timeout, log):
        self.host, self.timeout, self.log = host, timeout, log
        self.app = RcApp(host)
        self.guard = None

    def __enter__(self):
        if not self.app.status():
            return self  # Preserve an already stopped app.
        self.guard = subprocess.Popen(
            [sys.executable, "-m", "x2_grasp.rc_session", self.host, str(self.timeout)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, start_new_session=True)
        try:
            if not select.select([self.guard.stdout], [], [], 5)[0] or self.guard.stdout.readline().strip() != "READY":
                raise RuntimeError("RC restoration watchdog unavailable")
            self.app.set_running(False)
            self.log("Official RC temporarily stopped; restoration watchdog armed")
        except BaseException:
            self.__exit__(*sys.exc_info())
            raise
        return self

    def check(self):
        if self.guard is not None and self.guard.poll() is not None:
            raise RuntimeError("RC restoration watchdog exited; stop walking")

    def __exit__(self, *_):
        if self.guard is None:
            return
        # Closing the pipe is also the parent-death protocol.
        self.guard.stdin.close()
        try:
            self.guard.wait(timeout=45)
        except subprocess.TimeoutExpired:
            # Do not kill a restorer that might still be able to recover RC.
            self.app.set_running(True)
        if not self.app.status():
            self.app.set_running(True)
        self.log("Official RC restored and verified Running")
        self.guard = None


def restore_watchdog(host, timeout):
    app = RcApp(host)
    print("READY", flush=True)
    # EOF, explicit close, or the independent total deadline all restore RC.
    select.select([sys.stdin], [], [], timeout)
    for attempt in range(3):
        try:
            app.set_running(True)
            return
        except Exception:
            if attempt == 2:
                raise
            time.sleep(.5)


if __name__ == "__main__":
    restore_watchdog(sys.argv[1], float(sys.argv[2]))
