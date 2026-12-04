#!/usr/bin/env python3
"""Build a versioned collision snapshot from Unity's named-link exports."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull


def normalized_link(name):
    return (
        name.replace('L_hand_', 'left_hand_')
        .replace('R_hand_', 'right_hand_')
        .replace('L_omnipicker_', 'left_omnipicker_')
        .replace('R_omnipicker_', 'right_omnipicker_')
    )


def build_snapshot(raw, bounds_bytes):
    bounds = json.loads(bounds_bytes)
    sources = {}
    for shape in raw['shapes']:
        if not shape['convex']:
            continue
        key = (shape['link'], shape['collider_path'])
        if key in sources:
            raise ValueError(f'Duplicate collider path: {key}')
        sources[key] = shape

    indexes = {}
    output = {}
    consumed = set()
    for box in bounds['boxes']:
        if box['geometry_source'] != 'enabled_physical_collider':
            continue
        link = normalized_link(box['link'])
        index = indexes.get(link, 0)
        indexes[link] = index + 1
        if not box['mesh'].startswith('Assets/'):
            continue
        key = (box['link'], box['collider_path'])
        if key not in sources:
            raise ValueError(f'Missing convex mesh for collider: {key}')
        if key in consumed:
            raise ValueError(f'Duplicate bounds collider path: {key}')
        shape = sources[key]
        if shape['mesh'] != box['mesh'] or shape['collider'] != box['collider']:
            raise ValueError(f'Collider metadata differs between exports: {key}')
        points = np.array(
            [[point[axis] for axis in ('x', 'y', 'z')] for point in shape['vertices']], dtype=float
        )
        hull = ConvexHull(points)
        output[f'{link}_{index}'] = {
            'link': link,
            'collider': shape['collider'],
            'collider_path': shape['collider_path'],
            'mesh': shape['mesh'],
            'vertices': points[hull.vertices].tolist(),
        }
        consumed.add(key)
    if consumed != sources.keys():
        raise ValueError(f'Physical meshes without matching bounds: {sources.keys() - consumed}')
    return {
        'source': 'X2PhysicalMeshExporter.Capture: enabled convex MeshColliders, actual hull vertices in URDF link FLU',
        'bounds_sha256': hashlib.sha256(bounds_bytes).hexdigest(),
        'shapes': output,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--raw', type=Path, required=True)
    parser.add_argument('--bounds', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    snapshot = build_snapshot(json.loads(args.raw.read_bytes()), args.bounds.read_bytes())
    args.output.write_bytes((json.dumps(snapshot, separators=(',', ':')) + '\n').encode('utf-8'))
    print(f'Exported {len(snapshot["shapes"])} collision hulls; bounds {snapshot["bounds_sha256"]}')


if __name__ == '__main__':
    main()
