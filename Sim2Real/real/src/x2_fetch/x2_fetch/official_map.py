"""Official map export and pixel/metric coordinates; never modify vendor maps."""
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def grid_info(path):
    lines = Path(path).read_text().strip().splitlines()
    if len(lines) != 3:
        raise ValueError("grid_map_info.txt must have three lines")
    scale = float(lines[0])
    u, v = map(float, lines[1].split())
    width, height = map(int, lines[2].split())
    if not all(math.isfinite(x) for x in (scale, u, v)) or scale <= 0 or min(width, height) <= 0:
        raise ValueError("Invalid official grid geometry")
    return dict(pixels_per_meter=scale, origin_u=u, origin_v=v, width=width, height=height)


def world_to_pixel(info, x, y):
    if not all(math.isfinite(v) for v in (x, y)):
        raise ValueError("Initial pose must be finite")
    return (info['origin_u'] + x * info['pixels_per_meter'],
            info['origin_v'] - y * info['pixels_per_meter'])


def load_binding(manifest_path, points_path):
    manifest = json.loads(Path(manifest_path).read_text())
    points = yaml.safe_load(Path(points_path).read_text())
    if (manifest.get('backend') != 'aimdk' or int(manifest.get('map_id', 0)) <= 0
            or points.get('official_map_id') != manifest['map_id']
            or points.get('official_map_sha256') != manifest['map_sha256']
            or points.get('frame_id') != 'map'):
        raise ValueError("点位必须由同一官方地图导出并标记，不能使用 FAST-LIO 点位")
    return manifest


def export_map(root, scene, map_id, map_name):
    if int(map_id) <= 0:
        raise ValueError("Invalid official map ID")
    source, scene = Path(root) / str(map_id), Path(scene).expanduser()
    info = grid_info(source / 'grid_map_info.txt')
    config = yaml.safe_load((source / 'occupancy_map.yaml').read_text())
    # The installed vendor PNG is a palette image, not a grayscale occupancy map.
    # OpenCV BGR matches free_space/obstacle colours in the vendor YAML.
    image = cv2.imread(str(source / 'occupancy_map.png'), cv2.IMREAD_COLOR)
    if image is None or image.shape[:2] != (info['height'], info['width']):
        raise ValueError("Official PNG and grid metadata disagree")
    free, occupied = config.get('free_space'), config.get('obstacle')
    if not (isinstance(free, list) and isinstance(occupied, list) and len(free) == len(occupied) == 3
            and free != occupied):
        raise ValueError("Official map colour legend missing; refusing to guess free space")
    pgm = np.full(image.shape[:2], 205, dtype=np.uint8)
    pgm[np.all(image == free, axis=2)] = 254
    pgm[np.all(image == occupied, axis=2)] = 0
    digest = hashlib.sha256(pgm.tobytes() + json.dumps(info, sort_keys=True).encode()).hexdigest()
    manifest = dict(backend='aimdk', map_id=int(map_id), map_name=map_name, map_sha256=digest, **info)
    scene.mkdir(parents=True, exist_ok=True)
    binding_path, points_path = scene / 'official_map.json', scene / 'points.yaml'
    if points_path.exists():
        old = load_binding(binding_path, points_path)
        if old['map_id'] != map_id or old['map_sha256'] != digest:
            raise ValueError("该目录已绑定其他地图或地图已变更，请使用新的 scene_dir 重新标点")
    # Half-cell offset makes the existing editor's cell centres exactly match
    # AimDK x=(u-u0)/ppm, y=-(v-v0)/ppm, including the top-down image inversion.
    scale = info['pixels_per_meter']
    origin = [-(info['origin_u'] + .5)/scale,
              (info['origin_v'] - info['height'] + .5)/scale, 0.0]
    map_yaml = dict(image='map.pgm', resolution=1/scale, origin=origin,
                    negate=0, occupied_thresh=.65, free_thresh=.25)
    (scene / 'map.pgm').write_bytes(f"P5\n{info['width']} {info['height']}\n255\n".encode() + pgm.tobytes())
    (scene / 'map.yaml').write_text(yaml.safe_dump(map_yaml, sort_keys=False))
    binding_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
    if not points_path.exists():
        with points_path.open('x') as stream:
            yaml.safe_dump(dict(schema_version=1, name=map_name, frame_id='map',
                official_map_id=int(map_id), official_map_sha256=digest,
                waypoints=[], route=[dict(wait=0)]), stream, allow_unicode=True, sort_keys=False)
    return manifest, map_yaml, pgm
