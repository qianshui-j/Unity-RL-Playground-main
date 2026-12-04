import os
from pathlib import Path
import shutil
import subprocess

import pytest


@pytest.fixture
def robot_environment(tmp_path):
    if shutil.which("zsh") is None:
        pytest.skip("zsh is unavailable")
    scripts = Path(__file__).resolve().parents[3] / "scripts"
    workspace = tmp_path / "robot workspace"
    home = tmp_path / "home"
    ros_root = tmp_path / "ros"
    aimdk = tmp_path / "aimdk"
    for directory in (workspace / "scripts", workspace / "install", home / ".aima/env",
                      ros_root, aimdk / "install", tmp_path / "bin"):
        directory.mkdir(parents=True, exist_ok=True)
    for name in ("robot_env.zsh", "start_grasp_navigation.zsh"):
        shutil.copyfile(scripts / name, workspace / "scripts" / name)
    for path, label in ((ros_root / "setup.zsh", "ros"),
                        (home / ".aima/env/bashrc", "aima"),
                        (aimdk / "install/setup.zsh", "aimdk"),
                        (workspace / "install/setup.zsh", "workspace")):
        path.write_text(f'export ROBOT_ENV_ORDER="${{ROBOT_ENV_ORDER}}:{label}"\n')
    with (home / ".aima/env/bashrc").open("a") as stream:
        stream.write('source /missing/setup.bash\n')
    ros2 = tmp_path / "bin/ros2"
    ros2.write_text('#!/bin/sh\nprintf "%s\\n" "$ROBOT_ENV_ORDER" "$PWD" "$@"\n')
    ros2.chmod(0o755)
    environment = {**os.environ, "HOME": str(home), "X2_ROS_ROOT": str(ros_root),
                   "X2_AIMDK_WS": str(aimdk), "PATH": str(ros2.parent) + ":" + os.environ["PATH"],
                   "ROBOT_ENV_ORDER": ""}
    environment.pop("X2_GRASP_WS", None)
    return workspace, environment


@pytest.mark.parametrize("arguments", [[], ["execute:=true"],
                                     ["start_stage:=navigation", "execute:=false"],
                                     ["config_file:=/tmp/profile with spaces.yaml", "execute:=true"]])
def test_zsh_entry_sources_in_order_and_preserves_arguments(robot_environment, arguments):
    workspace, environment = robot_environment
    result = subprocess.run(["zsh", "-f", str(workspace / "scripts/start_grasp_navigation.zsh"),
                             *arguments], env=environment, capture_output=True, text=True, timeout=5)
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == [":ros:aima:aimdk:workspace", str(workspace),
                                         "launch", "x2_grasp", "grasp_then_navigate_301.launch.py",
                                         *arguments]


def test_missing_environment_stops_before_ros2(robot_environment):
    workspace, environment = robot_environment
    (workspace / "install/setup.zsh").unlink()
    result = subprocess.run(["zsh", "-f", str(workspace / "scripts/start_grasp_navigation.zsh")],
                            env=environment, capture_output=True, text=True, timeout=5)
    assert result.returncode != 0
    assert "Missing robot environment:" in result.stderr
    assert not result.stdout
