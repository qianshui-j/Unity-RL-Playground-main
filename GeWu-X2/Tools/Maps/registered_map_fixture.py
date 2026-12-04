"""Derive a temporary registration fixture from an existing map without changing its raster."""
import argparse
import json
import math
from pathlib import Path


def write_fixture(source: Path, destination: Path) -> None:
    definition = json.loads(source.read_text(encoding='utf-8'))
    yaw, x, y, z = .65, 1.3, -.8, .25
    cosine, sine = math.cos(yaw), math.sin(yaw)

    def point(value):
        return dict(x=cosine*value['x'] - sine*value['y'] + x,
                    y=sine*value['x'] + cosine*value['y'] + y,
                    z=value['z'] + z)

    definition['name'] = 'eldercare_registered'
    definition['id'] = 2
    definition['origin'] = point(definition['origin'])
    definition['originYaw'] += yaw
    definition['mapFromWorldTranslation'] = point(definition['mapFromWorldTranslation'])
    definition['mapFromWorldYaw'] += yaw
    destination.write_text(json.dumps(definition, indent=2) + '\n', encoding='utf-8')
    print(f'Existing-raster registration fixture: {destination}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    write_fixture(args.source, args.destination)
