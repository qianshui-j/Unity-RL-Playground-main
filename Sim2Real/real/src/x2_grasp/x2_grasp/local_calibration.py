"""Create and check local calibration configurations without ROS or motion."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from types import SimpleNamespace

import yaml

from x2_common.package_resources import package_file

from .grasp_parameters import DEFAULTS, validate_parameters


def _parameters(config: dict, node: str) -> dict:
    section = config.get(node)
    if not isinstance(section, dict) or not isinstance(
        section.get("ros__parameters"), dict
    ):
        raise ValueError(f"{node}.ros__parameters must be a mapping")
    return section["ros__parameters"]


def _finite_number(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return float(value)


def validate_calibration(config: dict) -> None:
    """Check calibration values and the existing grasp parameter contract."""
    if not isinstance(config, dict):
        raise ValueError("configuration must be a mapping")
    for node in (
        "/**",
        "x2_rgbd_localizer",
        "x2_grounding",
        "x2_apriltag_detector",
        "x2_grasp_node",
        "x2_command_publisher",
    ):
        _parameters(config, node)
    localizer = _parameters(config, "x2_rgbd_localizer")
    if localizer.get("alignment_mode") not in {"aligned", "software"}:
        raise ValueError("alignment_mode must be aligned or software")
    if localizer.get("rgb_coordinate_mode") not in {"raw", "rectified"}:
        raise ValueError("rgb_coordinate_mode must be raw or rectified")
    if type(localizer.get("software_extrinsics_set")) is not bool:
        raise ValueError("software_extrinsics_set must be a boolean")
    if (
        localizer["alignment_mode"] == "software"
        and not localizer["software_extrinsics_set"]
    ):
        raise ValueError("software alignment requires software_extrinsics_set: true")
    for name, length in (
        ("depth_to_rgb_rotation", 9),
        ("depth_to_rgb_translation_m", 3),
    ):
        values = localizer.get(name)
        if not isinstance(values, list) or len(values) != length:
            raise ValueError(f"{name} must contain {length} numbers")
        for value in values:
            _finite_number(value, name)
    rotation = localizer["depth_to_rgb_rotation"]
    for row in range(3):
        for column in range(3):
            product = sum(rotation[k * 3 + row] * rotation[k * 3 + column] for k in range(3))
            if not math.isclose(product, float(row == column), abs_tol=1e-6, rel_tol=0):
                raise ValueError("depth_to_rgb_rotation must be orthonormal")
    a, b, c, d, e, f, g, h, i = rotation
    determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if not math.isclose(determinant, 1.0, abs_tol=1e-6, rel_tol=0):
        raise ValueError("depth_to_rgb_rotation determinant must be +1")
    if _finite_number(localizer.get("depth_scale"), "depth_scale") < 0:
        raise ValueError("depth_scale cannot be negative")
    minimum = _finite_number(localizer.get("min_depth_m"), "min_depth_m")
    maximum = _finite_number(localizer.get("max_depth_m"), "max_depth_m")
    if not 0 < minimum < maximum:
        raise ValueError("depth range must satisfy 0 < min_depth_m < max_depth_m")
    tag_size = _parameters(config, "x2_apriltag_detector").get("tag_size_m")
    if _finite_number(tag_size, "tag_size_m") <= 0:
        raise ValueError("tag_size_m must be positive")
    grasp = {
        **DEFAULTS,
        **_parameters(config, "/**"),
        **_parameters(config, "x2_grasp_node"),
    }
    for name, default in DEFAULTS.items():
        if isinstance(default, float):
            _finite_number(grasp[name], name)
    for name in ("execute", "skip_mode_switch", "hold_after_grasp"):
        if type(grasp[name]) is not bool:
            raise ValueError(f"{name} must be a boolean")
    validate_parameters(SimpleNamespace(**grasp))


def load_calibration(path: Path) -> dict:
    """Read a complete ROS parameter file and validate its calibration."""
    with path.expanduser().open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    validate_calibration(config)
    return config


def create_calibration(path: Path, *, grasp_plane_z: float | None = None) -> Path:
    """Create a local profile from packaged defaults; never replace a profile."""
    template = package_file(
        "x2_grasp",
        "config/unified_grasp.yaml",
        source_root=Path(__file__).resolve().parents[1],
        require_exists=True,
    )
    config = load_calibration(template)
    if grasp_plane_z is not None:
        config["x2_grasp_node"]["ros__parameters"]["grasp_plane_z"] = grasp_plane_z
    config["x2_grasp_node"]["ros__parameters"]["execute"] = False
    validate_calibration(config)
    text = (
        "# Local calibration: verify measurements before real execution.\n"
        "# Camera transform: p_rgb = R * p_depth + t; translation is in metres.\n"
        "# grasp_plane_z: desired grasp height in base_link, not raw table height.\n"
        + yaml.safe_dump(config, allow_unicode=True, sort_keys=False)
    )
    destination = path.expanduser().resolve()
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("x", encoding="utf-8", newline="\n") as stream:
        stream.write(text)
    return destination


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Create/check local X2 calibration; does not connect to the robot."
    )
    commands = parser.add_subparsers(dest="command", required=True)
    create = commands.add_parser("init", help="create a new local YAML configuration")
    create.add_argument("config_file", type=Path)
    create.add_argument(
        "--grasp-plane-z", type=float, help="measured grasp height in base_link (metres)"
    )
    check = commands.add_parser("check", help="check an edited local configuration")
    check.add_argument("config_file", type=Path)
    args = parser.parse_args(argv)
    try:
        if args.command == "init":
            destination = create_calibration(
                args.config_file, grasp_plane_z=args.grasp_plane_z
            )
            print(f"Created: {destination}")
            print("Edit the measured calibration values, then run check.")
        else:
            config = load_calibration(args.config_file)
            localizer = config["x2_rgbd_localizer"]["ros__parameters"]
            grasp = config["x2_grasp_node"]["ros__parameters"]
            print(f"Configuration valid: {args.config_file.expanduser().resolve()}")
            print(f"alignment_mode: {localizer['alignment_mode']}")
            print(f"grasp_plane_z: {grasp.get('grasp_plane_z', DEFAULTS['grasp_plane_z'])} m")
            print("Checks do not establish calibration accuracy or IK reachability.")
    except (OSError, ValueError, TypeError, yaml.YAMLError, RuntimeError) as error:
        parser.exit(2, f"Calibration error: {error}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
