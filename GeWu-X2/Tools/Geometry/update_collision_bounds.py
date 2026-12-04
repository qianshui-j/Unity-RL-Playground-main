#!/usr/bin/env python3
"""Synchronize measured collision boxes and provenance with a Unity export."""

import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from scipy.spatial.transform import Rotation


def synchronize_models(bounds_path, urdf_directory):
    bounds_bytes = bounds_path.read_bytes()
    version = hashlib.sha256(bounds_bytes).hexdigest()
    collisions = {}
    indexes = {}
    for box in json.loads(bounds_bytes)['boxes']:
        link = (
            box['link']
            .replace('L_hand_', 'left_hand_')
            .replace('R_hand_', 'right_hand_')
            .replace('L_omnipicker_', 'left_omnipicker_')
            .replace('R_omnipicker_', 'right_omnipicker_')
        )
        index = indexes.get(link, 0)
        indexes[link] = index + 1
        collisions[f'{link}_measured_{index}'] = box

    for filename in ('full_body.urdf.xacro', 'measured_grippers.urdf.xacro'):
        path = urdf_directory / filename
        parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
        document = ET.parse(path, parser)
        updated = 0
        for element in document.iter():
            if element.tag is ET.Comment:
                if 'Geometry SHA256' in element.text:
                    element.text = f' Geometry SHA256 {version} '
                elif 'Unity collider export SHA256' in element.text:
                    element.text = f' Unity collider export SHA256 {version} '
                continue
            if element.tag != 'collision' or '_measured_' not in element.get('name', ''):
                continue
            box = collisions[element.attrib['name']]
            origin = element.find('origin')
            origin.set('xyz', ' '.join(f'{value:.10g}' for value in box['center']))
            angles = Rotation.from_quat(box['rotation_xyzw']).as_euler('xyz')
            origin.set('rpy', ' '.join(f'{value:.10g}' for value in angles))
            element.find('geometry/box').set(
                'size', ' '.join(f'{value:.10g}' for value in box['size'])
            )
            updated += 1
        ET.register_namespace('xacro', 'http://www.ros.org/wiki/xacro')
        document.write(path, encoding='utf-8', xml_declaration=True)
        print(f'{filename}: synchronized {updated} measured collisions, bounds {version}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bounds', type=Path, required=True)
    parser.add_argument('--urdf-directory', type=Path, required=True)
    args = parser.parse_args()
    synchronize_models(args.bounds, args.urdf_directory)


if __name__ == '__main__':
    main()
