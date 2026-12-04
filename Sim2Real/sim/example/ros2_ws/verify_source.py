#!/usr/bin/env python3
"""Verify the preserved robot SDK and separately recorded Unity geometry resources."""

import hashlib
import json
from pathlib import Path, PurePosixPath
import sys


def verify_source(workspace: Path) -> int:
    workspace = Path(workspace)
    sdk = json.loads((workspace / 'ROBOT_SOURCE_SHA256.json').read_text())
    simulation_path = workspace / 'SIMULATION_SOURCE_SHA256.json'
    simulation = json.loads(simulation_path.read_text()) if simulation_path.is_file() else {}
    if sdk.keys() & simulation.keys():
        raise ValueError('Simulation entries must not replace SDK records')
    for name in simulation:
        if not name.startswith('x2_grasp/urdf/simulation/'):
            raise ValueError('Simulation entries must belong to urdf/simulation')
    expected = {**sdk, **simulation}
    for name in expected:
        parts = PurePosixPath(name).parts
        if not parts or parts[0] != 'x2_grasp' or '..' in parts or '\\' in name:
            raise ValueError(f'Invalid source manifest path: {name}')
    source = workspace / 'src'
    actual = {
        path.relative_to(source).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in (source / 'x2_grasp').rglob('*')
        if path.is_file() and '__pycache__' not in path.parts and path.suffix != '.pyc'
    }
    missing = expected.keys() - actual.keys()
    added = actual.keys() - expected.keys()
    changed = {name for name in expected.keys() & actual.keys() if actual[name] != expected[name]}
    for difference, names in [('missing', missing), ('added', added), ('changed', changed)]:
        for name in sorted(names):
            print(f'{difference}: {name}', file=sys.stderr)
    if missing or added or changed:
        return 1
    print(f'Verified {len(sdk)} SDK files and {len(simulation)} simulation resources')
    return 0


if __name__ == '__main__':
    raise SystemExit(verify_source(Path(__file__).resolve().parent))
