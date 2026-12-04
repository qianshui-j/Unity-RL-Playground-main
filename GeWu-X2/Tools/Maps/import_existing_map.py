"""Package an already exported ElderCare map for the standalone Unity Player.

This converts existing raster data; it never samples a scene or builds a map.
Run with the ROS map directory, Unity map directory, stable ID and version.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import zlib


def read_pgm(path: Path) -> tuple[int, int, bytes]:
    content = path.read_bytes()
    offset = 0

    def token() -> bytes:
        nonlocal offset
        while offset < len(content):
            if content[offset] == ord("#"):
                offset = content.index(b"\n", offset) + 1
            elif content[offset] in b" \t\r\n":
                offset += 1
            else:
                break
        start = offset
        while offset < len(content) and content[offset] not in b" \t\r\n#":
            offset += 1
        return content[start:offset]

    if token() != b"P5":
        raise ValueError("Expected an existing binary P5 PGM")
    width, height, maximum = int(token()), int(token()), int(token())
    if maximum != 255 or width <= 0 or height <= 0:
        raise ValueError("Invalid PGM dimensions or bit depth")
    # P5 consumes exactly one header separator; raster bytes may themselves be whitespace.
    if content[offset:offset + 2] == b"\r\n":
        offset += 2
    else:
        offset += 1
    pixels = content[offset:]
    if len(pixels) != width * height or any(p not in (0, 205, 254) for p in pixels):
        raise ValueError("PGM must contain exactly width*height trinary pixels (0,205,254)")
    return width, height, pixels


def encode_png(width: int, height: int, pixels: bytes) -> bytes:
    def chunk(kind: bytes, value: bytes) -> bytes:
        return struct.pack(">I", len(value)) + kind + value + struct.pack(
            ">I", zlib.crc32(kind + value) & 0xFFFFFFFF)

    rows = b"".join(b"\0" + pixels[y * width:(y + 1) * width] for y in range(height))
    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))


def import_map(source: Path, output: Path, map_id: int, version: int) -> None:
    metadata_path = source / "eldercare.unity.json"
    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    if metadata["coordinateConvention"] != "ros_x=unity_z, ros_y=-unity_x, map_to_odom=identity":
        raise ValueError("The importer requires the existing map's known world registration")
    if map_id <= 0 or version <= 0:
        raise ValueError("Map ID and version must be positive and stable")
    width, height, pixels = read_pgm(source / "eldercare.pgm")
    if (width, height) != (metadata["width"], metadata["height"]):
        raise ValueError("Existing PGM dimensions and export metadata disagree")
    # Nav2's installed YAML is authoritative for its declared resolution/origin.
    yaml = (source / "eldercare.yaml").read_text(encoding="utf-8")
    fields = dict(line.split(":", 1) for line in yaml.splitlines() if ":" in line)
    if fields["image"].strip() != "eldercare.pgm" or fields["mode"].strip() != "trinary":
        raise ValueError("Expected the existing ElderCare trinary YAML")
    resolution = float(fields["resolution"])
    origin_x, origin_y, origin_yaw = json.loads(fields["origin"])
    if abs(resolution - metadata["resolution"]) > 1e-6:
        raise ValueError("YAML and exported resolution disagree")
    if (abs(origin_x - metadata["originRosX"]) > 1e-6
            or abs(origin_y - metadata["originRosY"]) > 1e-6 or abs(origin_yaw) > 1e-6):
        raise ValueError("YAML origin disagrees with the existing world registration")
    if fields["negate"].strip() != "0":
        raise ValueError("Expected the existing unnegated map")
    for pixel in set(pixels):
        occupancy = 1 - pixel / 255
        interpreted = (100 if occupancy > float(fields["occupied_thresh"])
                       else 0 if occupancy < float(fields["free_thresh"]) else -1)
        if interpreted != {0: 100, 205: -1, 254: 0}[pixel]:
            raise ValueError("YAML thresholds disagree with the trinary raster interpretation")
    png = encode_png(width, height, pixels)
    cells = []
    for row in range(height - 1, -1, -1):
        cells.extend({0: 100, 205: -1, 254: 0}[p] for p in pixels[row * width:(row + 1) * width])
    definition = {
        "name": "eldercare", "id": map_id, "version": version,
        "width": width, "height": height, "resolution": resolution,
        "origin": {"x": origin_x, "y": origin_y, "z": 0}, "originYaw": origin_yaw,
        "mapFromWorldTranslation": {"x": 0, "y": 0, "z": 0}, "mapFromWorldYaw": 0,
        "image": "eldercare.png", "imageSha256": hashlib.sha256(png).hexdigest(),
        "sourcePgmSha256": hashlib.sha256((source / "eldercare.pgm").read_bytes()).hexdigest(),
        "sourceMetadataSha256": hashlib.sha256(metadata_path.read_bytes()).hexdigest(),
        "cells": cells,
    }
    output.mkdir(parents=True, exist_ok=True)
    (output / "eldercare.png").write_bytes(png)
    (output / "eldercare.json").write_text(json.dumps(definition, ensure_ascii=False, indent=2) + "\n",
                                           encoding="utf-8")
    u = -origin_x / resolution - 0.5
    v = height - 0.5 + origin_y / resolution
    (output / "grid_map_info.txt").write_text(
        f"{1 / resolution:.9g}\n{u:.9g} {v:.9g}\n{width} {height}\n", encoding="utf-8")
    print(f"Packaged existing map eldercare id={map_id} version={version}, {width}x{height}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--id", type=int, required=True)
    parser.add_argument("--version", type=int, required=True)
    args = parser.parse_args()
    import_map(args.source, args.output, args.id, args.version)
