"""Run the real zsh entry with fake underlays and ros2, without starting ROS."""
import os
from pathlib import Path
import shutil
import subprocess

import pytest


def test_fetch_entry_loads_navigation_and_preserves_sdk_priority(tmp_path):
    if shutil.which("zsh") is None:
        pytest.skip("zsh unavailable")
    scripts = Path(__file__).resolve().parents[3] / "scripts"
    workspace = tmp_path / "grasp workspace"
    nav = tmp_path / "navigation workspace"
    sdk = tmp_path / "sdk"
    ros = tmp_path / "ros"
    user_dir = tmp_path / "user"
    for directory in (workspace / "scripts", workspace / "install", nav / "tools",
                      sdk / "install", ros, user_dir / ".aima/env", tmp_path / "bin"):
        directory.mkdir(parents=True)
    for name in ("start_fetch_water.zsh", "fetch_nav2_env.zsh", "robot_env.zsh"):
        shutil.copyfile(scripts / name, workspace / "scripts" / name)
    # Reproduce the official-only entry removing the legacy workspace variable.
    (workspace / "scripts/fetch_env.zsh").write_text("unset X2_NAV_WS\n")
    for path, label in ((ros / "setup.zsh", "ros"),
                        (user_dir / ".aima/env/bashrc", "aima"),
                        (sdk / "install/setup.zsh", "sdk"),
                        (workspace / "install/setup.zsh", "grasp"),
                        (nav / "tools/deploy_246_environment.zsh", "navigation"),
                        (sdk / "install/local_setup.zsh", "sdk_local"),
                        (workspace / "install/local_setup.zsh", "grasp_local")):
        path.write_text(f'export FETCH_ENV_ORDER="${{FETCH_ENV_ORDER}}:{label}"\n')
    ros2 = tmp_path / "bin/ros2"
    ros2.write_text('#!/bin/sh\nprintf "%s\\n" "$FETCH_ENV_ORDER" "$PWD" "$@"\n')
    ros2.chmod(0o755)
    environment = {**os.environ, "HOME": str(user_dir), "X2_GRASP_WS": str(workspace),
        "X2_NAV_WS": str(nav), "X2_AIMDK_WS": str(sdk), "X2_ROS_ROOT": str(ros),
        "FETCH_ENV_ORDER": "", "PATH": str(ros2.parent) + ":" + os.environ["PATH"]}
    args = ["execute:=true", "points_file:=/tmp/map with spaces/points.yaml"]
    result = subprocess.run(["zsh", "-f", str(workspace / "scripts/start_fetch_water.zsh"), *args],
                            env=environment, text=True, capture_output=True, timeout=10)
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == [
        ":ros:aima:sdk:grasp:navigation:sdk_local:grasp_local", str(workspace),
        "launch", "x2_fetch", "fetch_water.launch.py", f"navigation_workspace:={nav}", *args]
