from pathlib import Path

import pytest
import yaml

from x2_grasp.local_calibration import (
    create_calibration,
    load_calibration,
    main,
    validate_calibration,
)


@pytest.fixture
def config():
    return load_calibration(
        Path(__file__).resolve().parents[1] / "config/unified_grasp.yaml"
    )


def test_create_measured_profile_without_overwriting_defaults_or_existing_file(tmp_path):
    template = Path(__file__).resolve().parents[1] / "config/unified_grasp.yaml"
    original = template.read_bytes()
    destination = tmp_path / "robot/table.yaml"
    create_calibration(destination, grasp_plane_z=0.21)
    profile = load_calibration(destination)
    assert profile["x2_grasp_node"]["ros__parameters"]["grasp_plane_z"] == 0.21
    assert profile["x2_grasp_node"]["ros__parameters"]["execute"] is False
    assert template.read_bytes() == original
    with pytest.raises(FileExistsError):
        create_calibration(destination, grasp_plane_z=0.3)
    assert load_calibration(destination) == profile


@pytest.mark.parametrize(
    "name,value",
    [
        ("depth_to_rgb_rotation", [1.0] * 9),
        ("depth_to_rgb_rotation", [-1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
        ("depth_to_rgb_translation_m", [0.0, float("nan"), 0.0]),
        ("depth_to_rgb_translation_m", [0.0, 0.0]),
        ("depth_scale", -1.0),
        ("alignment_mode", "unknown"),
        ("rgb_coordinate_mode", "unknown"),
        ("software_extrinsics_set", "false"),
    ],
)
def test_invalid_camera_calibration_is_rejected(config, name, value):
    config["x2_rgbd_localizer"]["ros__parameters"][name] = value
    with pytest.raises(ValueError):
        validate_calibration(config)


def test_software_alignment_requires_confirmed_extrinsics(config):
    localizer = config["x2_rgbd_localizer"]["ros__parameters"]
    localizer["alignment_mode"] = "software"
    localizer["software_extrinsics_set"] = False
    with pytest.raises(ValueError, match="software_extrinsics_set"):
        validate_calibration(config)
    localizer["software_extrinsics_set"] = True
    localizer["depth_to_rgb_rotation"] = [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    localizer["depth_to_rgb_translation_m"] = [0.01, 0.0, 0.0]
    validate_calibration(config)


@pytest.mark.parametrize(
    "name,value",
    [
        ("grasp_plane_z", float("nan")),
        ("grasp_plane_z", "0.2"),
        ("grasp_plane_z", True),
        ("post_grasp_lift", 0.01),
        ("gripper_reach", -0.1),
        ("execute", "false"),
    ],
)
def test_invalid_grasp_calibration_is_rejected(config, name, value):
    config["x2_grasp_node"]["ros__parameters"][name] = value
    with pytest.raises(ValueError):
        validate_calibration(config)


def test_invalid_measurement_does_not_create_file(tmp_path):
    path = tmp_path / "invalid.yaml"
    with pytest.raises(ValueError, match="finite"):
        create_calibration(path, grasp_plane_z=float("inf"))
    assert not path.exists()


def test_cli_round_trip_and_invalid_structure(tmp_path, capsys):
    path = tmp_path / "calibration.yaml"
    assert main(["init", str(path), "--grasp-plane-z", "0.21"]) == 0
    assert main(["check", str(path)]) == 0
    assert "0.21 m" in capsys.readouterr().out
    path.write_text(yaml.safe_dump({"x2_grasp_node": {}}), encoding="utf-8")
    with pytest.raises(SystemExit) as result:
        main(["check", str(path)])
    assert result.value.code == 2
    assert "must be a mapping" in capsys.readouterr().err
