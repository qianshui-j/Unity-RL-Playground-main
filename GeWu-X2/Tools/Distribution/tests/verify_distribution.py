"""Compare unpacked portable releases with both Player builds."""
import argparse
import hashlib
import json
from pathlib import Path
import tarfile
import zipfile
import subprocess
import tempfile


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build_files(directory):
    return {
        path.relative_to(directory).as_posix(): digest(path)
        for path in directory.rglob("*")
        if path.is_file() and path.suffix != ".pdb" and not path.name.endswith("_timers.json")
        and path.relative_to(directory).parts[0] != "Logs"
        and not any(part.endswith(("_BurstDebugInformation_DoNotShip",
                                   "_BackUpThisFolder_ButDontShipItWithYourGame"))
                    for part in path.relative_to(directory).parts)
    }


def compare(platform, expected, actual):
    missing = sorted(expected.keys() - actual.keys())
    unexpected = sorted(actual.keys() - expected.keys())
    changed = sorted(name for name in expected.keys() & actual.keys()
                     if expected[name] != actual[name])
    if missing or unexpected or changed:
        raise AssertionError({
            "platform": platform, "missing": missing, "unexpected": unexpected, "changed": changed})
    return {"all_files_match_build": True, "files": len(actual)}


def main():
    repository = Path(__file__).resolve().parents[4]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--windows-build", type=Path, default=repository / "build/Windows")
    parser.add_argument("--linux-build", type=Path, default=repository / "build/Linux")
    parser.add_argument("--windows-archive", type=Path,
                        default=repository / "release/X02ElderCareSimulator-Windows-x86_64-Portable.7z")
    parser.add_argument("--sevenzip", default="7z", help="7z executable used to verify/extract .7z archives")
    parser.add_argument("--windows-directory", "--windows-install", dest="windows_directory",
                        type=Path, required=True, help="freshly extracted portable directory")
    parser.add_argument("--linux-archive", type=Path, required=True,
                        help="portable tar.xz whose detached CMS signature was verified")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    reports = {}
    windows = {path.relative_to(args.windows_directory).as_posix(): digest(path)
               for path in args.windows_directory.rglob("*")
               if path.is_file()}
    reports["Windows"] = compare("Windows", build_files(args.windows_build), windows)
    if args.windows_archive.suffix == ".7z":
        subprocess.run([args.sevenzip, "t", "-bso0", "-bsp0", str(args.windows_archive)], check=True)
        with tempfile.TemporaryDirectory(prefix="x02-archive-verify-") as temporary:
            subprocess.run([args.sevenzip, "x", "-y", "-bso0", "-bsp0",
                            f"-o{temporary}", str(args.windows_archive)], check=True)
            extracted = Path(temporary)
            archived_windows = {p.relative_to(extracted).as_posix(): digest(p)
                                for p in extracted.rglob("*") if p.is_file()}
            compare("Windows 7z", windows, archived_windows)
    else:
        with zipfile.ZipFile(args.windows_archive) as bundle:
            archived_windows = {}
            for member in bundle.infolist():
                if member.is_dir():
                    continue
                if member.filename in archived_windows:
                    raise AssertionError(f"Duplicate archive entry: {member.filename}")
                archived_windows[member.filename] = hashlib.sha256(bundle.read(member)).hexdigest()
            compare("Windows ZIP", windows, archived_windows)
    with tarfile.open(args.linux_archive) as bundle:
        linux = {}
        for member in bundle.getmembers():
            if member.isdir():
                continue
            if not member.isfile():
                raise AssertionError(f"Unexpected archive entry type: {member.name}")
            name = Path(member.name).as_posix()
            if name in {
                "run-simulator.sh", "X02ElderCareSimulator",
                "X02ElderCareSimulator_Data/StreamingAssets/ZenohBridge/linux-x86_64/zenoh-bridge-ros2dds",
            } and not member.mode & 0o111:
                raise AssertionError(f"Missing executable permission: {name}")
            if name in linux:
                raise AssertionError(f"Duplicate archive entry: {name}")
            linux[name] = hashlib.sha256(bundle.extractfile(member).read()).hexdigest()
    reports["Linux"] = compare("Linux", build_files(args.linux_build), linux)
    for platform, artifact in (
        ("Windows", args.windows_archive),
        ("Linux", args.linux_archive),
    ):
        record = json.loads(Path(str(artifact) + ".json").read_text(encoding="utf-8-sig"))
        assert digest(artifact) == record["sha256"].lower(), artifact.name
        reports[platform]["package"] = record
    reports["connector"] = json.loads(
        (repository / "unity/Packages/com.x02.robotics.ros2-zenoh-connector/package.json")
        .read_text(encoding="utf-8"))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(reports, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(reports, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
