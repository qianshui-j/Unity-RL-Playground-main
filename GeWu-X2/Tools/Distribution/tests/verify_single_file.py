"""Verify a signed single-file launcher's extracted runtime against the Player build."""
import argparse
import json
import os
from pathlib import Path
import subprocess

from verify_distribution import build_files, compare, digest


def main():
    repository = Path(__file__).resolve().parents[4]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", type=Path, required=True)
    parser.add_argument("--build", type=Path, default=repository / "build/Windows")
    parser.add_argument("--cache-parent", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    environment = dict(os.environ, PATH="", X02_PORTABLE_CACHE=str(args.cache_parent.resolve()))
    subprocess.run([str(args.exe.resolve()), "--portable-extract-only"],
                   env=environment, check=True, timeout=300)
    roots = [p for p in args.cache_parent.iterdir()
             if len(p.name) == 16 and all(c in "0123456789abcdef" for c in p.name)
             and (p / ".complete").is_file()]
    if len(roots) != 1:
        raise AssertionError(f"Expected one version in the isolated verification cache: {roots}")
    root = roots[0]
    actual = build_files(root)
    actual.pop(".complete", None)
    report = compare("Windows single EXE", build_files(args.build), actual)
    record = json.loads(Path(str(args.exe) + ".json").read_text(encoding="utf-8-sig"))
    assert digest(args.exe) == record["sha256"].lower()
    checksum = args.exe.with_suffix(".sha256").read_text().split()[0]
    assert checksum.lower() == record["sha256"].lower()
    report.update(package=record, cache=str(root.resolve()), empty_path=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
