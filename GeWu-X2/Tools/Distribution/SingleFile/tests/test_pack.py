import importlib.util
import ctypes
from ctypes import wintypes
import os
from pathlib import Path
import random
import subprocess
import struct
import tempfile
import time
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "pack.py"
spec = importlib.util.spec_from_file_location("unity_packager", SCRIPT)
pack = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pack)


class PackagerTests(unittest.TestCase):
    def setUp(self):
        scratch = SCRIPT.parents[4] / ".diagnostics" / "single-file-tests"
        scratch.mkdir(parents=True, exist_ok=True)
        self.temp = tempfile.TemporaryDirectory(dir=scratch)
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.source = self.root / "build"
        self.source.mkdir()
        (self.source / "Robot.exe").write_bytes(b"stub")
        data = self.source / "Robot_Data"
        data.mkdir()
        (data / "globalgamemanagers").write_bytes(b"unity data")
        self.output = self.root / "release" / "RobotPortable.exe"

    def test_accepts_complete_build(self):
        pack.validate(self.source, Path("Robot.exe"), self.output, None)
        self.assertEqual(len(pack.collect(self.source)), 2)

    def test_rejects_output_inside_source(self):
        with self.assertRaisesRegex(ValueError, "outside"):
            pack.validate(self.source, Path("Robot.exe"), self.source / "release.exe", None)

    def test_rejects_missing_data(self):
        (self.source / "Robot_Data" / "globalgamemanagers").unlink()
        with self.assertRaisesRegex(ValueError, "globalgamemanagers"):
            pack.validate(self.source, Path("Robot.exe"), self.output, None)

    def test_rejects_bad_player_path(self):
        with self.assertRaisesRegex(ValueError, "top-level"):
            pack.validate(self.source, Path("../Robot.exe"), self.output, None)

    def test_builds_single_exe(self):
        checksum = pack.build(self.source, Path("Robot.exe"), self.output)
        self.assertEqual(checksum, pack.sha256(self.output))
        self.assertEqual(
            self.output.with_suffix(".sha256").read_text(encoding="utf-8"),
            f"{checksum}  {self.output.name}\n",
        )
        self.assertGreater(self.output.stat().st_size, 0)
        cache = self.root / "cache"
        cache.mkdir()
        env = dict(os.environ, UNITY_PORTABLE_CACHE=str(cache))
        subprocess.run([str(self.output), "--portable-extract-only"],
                       env=env, check=True, timeout=30)
        extracted = list(cache.glob("*/Robot.exe"))
        self.assertEqual(len(extracted), 1)
        self.assertEqual(extracted[0].read_bytes(), b"stub")

    def test_builds_with_icon(self):
        icon = self.root / "app.ico"
        width = height = 16
        pixels = b"\x00\x80\xff\xff" * (width * height)
        mask = b"\x00" * (height * 4)
        bitmap = struct.pack("<IiiHHIIiiII", 40, width, height * 2, 1, 32,
                             0, len(pixels), 0, 0, 0, 0) + pixels + mask
        icon.write_bytes(
            struct.pack("<HHH", 0, 1, 1)
            + struct.pack("<BBBBHHII", width, height, 0, 0, 1, 32,
                          len(bitmap), 22)
            + bitmap
        )
        pack.build(self.source, Path("Robot.exe"), self.output, icon)
        self.assertTrue(self.output.is_file())

    def test_size_failure_preserves_existing_release(self):
        self.output.parent.mkdir()
        self.output.write_bytes(b"previous release")
        checksum = self.output.with_suffix(".sha256")
        checksum.write_text("previous checksum", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "must be below"):
            pack.build(self.source, Path("Robot.exe"), self.output, max_bytes=1)
        self.assertEqual(self.output.read_bytes(), b"previous release")
        self.assertEqual(checksum.read_text(encoding="utf-8"), "previous checksum")

    def test_builds_with_x2_icon(self):
        icon = SCRIPT.parent / "assets" / "GongxunAppIcon.ico"
        pack.build(self.source, Path("Robot.exe"), self.output, icon)
        self.assertTrue(self.output.is_file())

    def test_builds_with_non_ascii_output_name(self):
        self.output = self.output.with_name("x2模拟器.exe")
        checksum = pack.build(self.source, Path("Robot.exe"), self.output)
        self.assertEqual(
            self.output.with_suffix(".sha256").read_text(encoding="utf-8"),
            f"{checksum}  {self.output.name}\n",
        )

    def test_solid_compression_and_large_binary_roundtrip(self):
        # Repeated incompressible blocks in separate files only benefit from
        # a shared dictionary; also exercise more than one decoder window flush.
        block = random.Random(42).randbytes(256 * 1024)
        for name in ("first.bin", "second.bin"):
            (self.source / "Robot_Data" / name).write_bytes(block)
        pack.build(self.source, Path("Robot.exe"), self.output)
        self.assertLess(self.output.stat().st_size, 400_000)
        cache = self.root / "solid-cache"
        subprocess.run([str(self.output), "--portable-extract-only"],
                       env=dict(os.environ, UNITY_PORTABLE_CACHE=str(cache)),
                       check=True, timeout=30)
        for name in ("first.bin", "second.bin"):
            extracted = list(cache.glob("*/Robot_Data/" + name))
            self.assertEqual(len(extracted), 1)
            self.assertEqual(extracted[0].read_bytes(), block)
        self.assertFalse(list(cache.glob("payload-*.tmp")))

    def test_repairs_corrupted_completed_cache(self):
        pack.build(self.source, Path("Robot.exe"), self.output)
        cache = self.root / "repair-cache"
        environment = dict(os.environ, UNITY_PORTABLE_CACHE=str(cache))
        subprocess.run([str(self.output), "--portable-extract-only"],
                       env=environment, check=True, timeout=30)
        cached_data = next(cache.glob("*/Robot_Data/globalgamemanagers"))
        cached_data.write_bytes(b"corrupted cache")
        subprocess.run([str(self.output), "--portable-extract-only"],
                       env=environment, check=True, timeout=30)
        self.assertEqual(cached_data.read_bytes(), b"unity data")
        self.assertFalse(list(cache.glob("s-*")))
        self.assertFalse(list(cache.glob("payload-*.tmp")))

    def test_concurrent_extraction_uses_one_verified_cache(self):
        pack.build(self.source, Path("Robot.exe"), self.output)
        cache = self.root / "concurrent-cache"
        environment = dict(os.environ, UNITY_PORTABLE_CACHE=str(cache))
        first = subprocess.Popen([str(self.output), "--portable-extract-only"], env=environment)
        second = subprocess.Popen([str(self.output), "--portable-extract-only"], env=environment)
        try:
            self.assertEqual(first.wait(timeout=30), 0)
            self.assertEqual(second.wait(timeout=30), 0)
        finally:
            for process in (first, second):
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=5)
        self.assertEqual(len(list(cache.glob("*/.complete"))), 1)
        self.assertEqual(next(cache.glob("*/Robot.exe")).read_bytes(), b"stub")
        self.assertFalse(list(cache.glob("s-*")))
        self.assertFalse(list(cache.glob("payload-*.tmp")))

    def test_closing_startup_cancels_wait_for_another_extraction(self):
        pack.build(self.source, Path("Robot.exe"), self.output)
        cache = self.root / "cancel-cache"
        environment = dict(os.environ, UNITY_PORTABLE_CACHE=str(cache))
        subprocess.run([str(self.output), "--portable-extract-only"],
                       env=environment, check=True, timeout=30)
        version = next(cache.glob("*/.complete")).read_text()
        kernel = ctypes.WinDLL("kernel32", use_last_error=True)
        kernel.CreateMutexW.argtypes = [ctypes.c_void_p, wintypes.BOOL, wintypes.LPCWSTR]
        kernel.CreateMutexW.restype = wintypes.HANDLE
        kernel.ReleaseMutex.argtypes = [wintypes.HANDLE]
        kernel.CloseHandle.argtypes = [wintypes.HANDLE]
        mutex = kernel.CreateMutexW(None, True, "Local\\X02Portable_" + version)
        self.assertTrue(mutex)
        process = None
        try:
            startup = subprocess.STARTUPINFO()
            startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
            startup.wShowWindow = 0
            process = subprocess.Popen([str(self.output)], env=environment, startupinfo=startup)
            user = ctypes.WinDLL("user32", use_last_error=True)
            callback_type = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
            user.EnumWindows.argtypes = [callback_type, wintypes.LPARAM]
            user.GetWindowThreadProcessId.argtypes = [wintypes.HWND, ctypes.POINTER(wintypes.DWORD)]
            user.GetWindowTextW.argtypes = [wintypes.HWND, wintypes.LPWSTR, ctypes.c_int]
            user.PostMessageW.argtypes = [wintypes.HWND, wintypes.UINT, wintypes.WPARAM, wintypes.LPARAM]
            windows = []

            @callback_type
            def collect(window, unused):
                owner = wintypes.DWORD()
                user.GetWindowThreadProcessId(window, ctypes.byref(owner))
                if owner.value == process.pid:
                    caption = ctypes.create_unicode_buffer(128)
                    user.GetWindowTextW(window, caption, len(caption))
                    if caption.value == self.output.stem:
                        windows.append(window)
                return True

            deadline = time.monotonic() + 10
            while not windows and time.monotonic() < deadline:
                user.EnumWindows(collect, 0)
                time.sleep(0.05)
            self.assertTrue(windows, "The startup process did not create its window.")
            for window in windows:
                user.PostMessageW(window, 0x0010, 0, 0)
            self.assertEqual(process.wait(timeout=5), 0)
            self.assertEqual(len(list(cache.glob("*/.complete"))), 1)
            self.assertFalse(list(cache.glob("s-*")))
        finally:
            if process is not None and process.poll() is None:
                process.kill()
                process.wait(timeout=5)
            kernel.ReleaseMutex(mutex)
            kernel.CloseHandle(mutex)

    def test_excludes_build_diagnostics_but_keeps_runtime_files(self):
        (self.source / "Logs").mkdir()
        (self.source / "Logs" / "Player.log").write_text("local log")
        (self.source / "Robot.pdb").write_bytes(b"symbols")
        (self.source / "Robot_timers.json").write_text("{}")
        debug = self.source / "Robot_BurstDebugInformation_DoNotShip"
        debug.mkdir()
        (debug / "debug.dll").write_bytes(b"not a runtime dependency")
        self.assertEqual(len(pack.collect(self.source)), 2)

    def test_unknown_dll_in_cache_is_not_reused(self):
        pack.build(self.source, Path("Robot.exe"), self.output)
        cache = self.root / "injected-cache"
        environment = dict(os.environ, X02_PORTABLE_CACHE=str(cache))
        subprocess.run([str(self.output), "--portable-extract-only"], env=environment, check=True)
        current = next(cache.glob("*/.complete")).parent
        (current / "version.dll").write_bytes(b"unexpected executable code")
        subprocess.run([str(self.output), "--portable-extract-only"], env=environment, check=True)
        self.assertFalse((current / "version.dll").exists())
        self.assertEqual((current / "Robot.exe").read_bytes(), b"stub")

    def test_rebuilt_version_uses_separate_cache(self):
        cache = self.root / "version-cache"
        environment = dict(os.environ, X02_PORTABLE_CACHE=str(cache))
        pack.build(self.source, Path("Robot.exe"), self.output)
        subprocess.run([str(self.output), "--portable-extract-only"], env=environment, check=True)
        old = next(cache.glob("*/Robot_Data/globalgamemanagers"))
        (self.source / "Robot_Data/globalgamemanagers").write_bytes(b"new version")
        pack.build(self.source, Path("Robot.exe"), self.output)
        subprocess.run([str(self.output), "--portable-extract-only"], env=environment, check=True)
        self.assertEqual(len(list(cache.glob("*/.complete"))), 2)
        self.assertEqual(old.read_bytes(), b"unity data")
        self.assertEqual({p.read_bytes() for p in cache.glob("*/Robot_Data/globalgamemanagers")},
                         {b"unity data", b"new version"})

    def test_runtime_logs_and_scene_timers_do_not_invalidate_cache(self):
        pack.build(self.source, Path("Robot.exe"), self.output)
        cache = self.root / "runtime-cache"
        environment = dict(os.environ, X02_PORTABLE_CACHE=str(cache))
        subprocess.run([str(self.output), "--portable-extract-only"], env=environment, check=True)
        current = next(cache.glob("*/.complete")).parent
        timers = current / "Robot_Data/ML-Agents/Timers"
        timers.mkdir(parents=True)
        (timers / "Simulation_timers.json").write_text("{}")
        (current / "Logs").mkdir()
        (current / "Logs/Player.log").write_text("runtime log")
        subprocess.run([str(self.output), "--portable-extract-only"], env=environment, check=True)
        self.assertFalse(list(cache.glob("old-*")))
        self.assertTrue((current / "Logs/Player.log").is_file())


if __name__ == "__main__":
    unittest.main()
