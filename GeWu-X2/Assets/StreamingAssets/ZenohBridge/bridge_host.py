"""Own a ROS 2 DDS bridge for the lifetime of the Player's stdin pipe."""
import argparse
import json
import os
import pathlib
import platform
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=7447)
    parser.add_argument("--domain", type=int, default=70)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or not 0 <= args.domain <= 232:
        parser.error("port must be 1..65535 and domain must be 0..232")
    if sys.platform != "linux" or platform.machine() != "x86_64":
        parser.error("the bundled ROS domain host requires Ubuntu 22.04 x86_64 / ROS 2 Humble")
    release = pathlib.Path("/etc/os-release").read_text()
    if 'VERSION_ID="22.04"' not in release or "ID=ubuntu" not in release:
        parser.error("the validated ROS domain host is Ubuntu 22.04")

    binary = pathlib.Path(__file__).resolve().parent / "linux-x86_64/zenoh-bridge-ros2dds"
    binary.chmod(binary.stat().st_mode | 0o111)
    stopped = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.set())

    def watch_parent() -> None:
        # EOF also occurs if the Player crashes or the WSL launcher is killed.
        # Avoid holding BufferedReader's lock during interpreter shutdown when
        # the bridge fails while the parent's pipe is still open.
        while os.read(sys.stdin.fileno(), 4096):
            pass
        stopped.set()

    threading.Thread(target=watch_parent, daemon=True).start()
    config = {
        "mode": "router",
        "listen": {"endpoints": [f"tcp/127.0.0.1:{args.port}"]},
        "scouting": {"multicast": {"enabled": False}},
        "plugins": {"ros2dds": {
            # The shared XML restricts DDS to loopback for both the bridge and
            # ROS nodes; avoid the plugin prepending a second interface entry.
            "domain": args.domain, "ros_localhost_only": False,
        }},
    }
    environment = dict(os.environ, ROS_DISTRO="humble", ROS_DOMAIN_ID=str(args.domain),
                       ROS_LOCALHOST_ONLY="0", RUST_LOG=os.environ.get("RUST_LOG", "warn"),
                       CYCLONEDDS_URI=str(binary.parent.parent / "cyclonedds.xml"))
    with tempfile.TemporaryDirectory(prefix="x02-zenoh-") as temporary:
        configuration = pathlib.Path(temporary) / "bridge.json"
        configuration.write_text(json.dumps(config))
        # Do not attach to an unrelated process occupying the configured port.
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", args.port))
        child = subprocess.Popen([str(binary), "-c", str(configuration)], env=environment,
                                 stdin=subprocess.DEVNULL, stdout=sys.stderr, stderr=sys.stderr)
        try:
            deadline = time.monotonic() + 20
            while child.poll() is None and not stopped.is_set():
                try:
                    with socket.create_connection(("127.0.0.1", args.port), timeout=0.2):
                        print("X02_ZENOH_READY", flush=True)
                        break
                except OSError:
                    if time.monotonic() > deadline:
                        raise TimeoutError("zenoh-bridge-ros2dds did not start listening")
                    stopped.wait(0.1)
            while child.poll() is None and not stopped.wait(0.2):
                pass
            return 0 if stopped.is_set() else (child.returncode or 1)
        finally:
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()


if __name__ == "__main__":
    raise SystemExit(main())
