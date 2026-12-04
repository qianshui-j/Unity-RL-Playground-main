"""Rebuild the offline Lucide atlas. Install Pillow and resvg-py==0.5.0 first."""
from __future__ import annotations

import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import hashlib
from io import BytesIO
import json
from pathlib import Path
from urllib.request import Request, urlopen
import xml.etree.ElementTree as ET

from PIL import Image
import resvg_py

COMMIT = 'd672fc43dbf60962d9d829e35bc3b3e5ed89a178'
ICONS = (
    ('Robot', 'bot'), ('Cup', 'cup-soda'), ('Bottle', 'pill-bottle'),
    ('MedicineBox', 'briefcase-medical'), ('Milk', 'milk'), ('Overview', 'house'),
    ('Follow', 'person-standing'), ('Top', 'grid-2x2'), ('Grasp', 'hand'),
    ('Play', 'play'), ('Pause', 'pause'), ('Reset', 'rotate-ccw'),
    ('Settings', 'settings'), ('History', 'list'), ('Check', 'check'), ('Close', 'x'),
    ('Minimize', 'minus'), ('Maximize', 'square'), ('Restore', 'copy'),
    ('Spinner', 'loader-circle'), ('Fullscreen', 'maximize'), ('ExitFullscreen', 'minimize'),
)
CELL = 128
COLUMNS, ROWS = 8, 4
HERE = Path(__file__).resolve().parent
VENDOR = HERE / 'Lucide'
UNITY = HERE.parents[1]
ATLAS = UNITY / 'Assets/Resources/OperatorUi/LucideAtlas.png'
NOTICE = UNITY / 'Assets/StreamingAssets/ThirdPartyNotices/Lucide.txt'


def fetch(relative: str) -> None:
    request = Request(
        f'https://api.github.com/repos/lucide-icons/lucide/contents/{relative}?ref={COMMIT}',
        headers={'User-Agent': 'X02-Icon-Importer', 'Accept': 'application/vnd.github+json'})
    with urlopen(request, timeout=30) as response:
        data = base64.b64decode(json.load(response)['content'])
    target = VENDOR / relative
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(data)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fetch', action='store_true', help='Fetch the pinned upstream files.')
    args = parser.parse_args()
    if args.fetch:
        with ThreadPoolExecutor(max_workers=4) as pool:
            list(pool.map(fetch, ['LICENSE', *(f'icons/{name}.svg' for _, name in ICONS)]))
    atlas = Image.new('RGBA', (CELL * COLUMNS, CELL * ROWS), (255, 255, 255, 0))
    records = []
    for index, (symbol, name) in enumerate(ICONS):
        source = VENDOR / f'icons/{name}.svg'
        raw = source.read_bytes()
        svg = ET.fromstring(raw)
        svg.set('stroke', '#ffffff')
        png = resvg_py.svg_to_bytes(svg_string=ET.tostring(svg, encoding='unicode'),
                                   width=CELL, height=CELL, skip_system_fonts=True)
        image = Image.open(BytesIO(png)).convert('RGBA')
        if image.getchannel('A').getbbox() is None:
            raise RuntimeError(f'Empty icon: {name}')
        # Use white RGB even in transparent texels to avoid dark filter fringes.
        tile = Image.new('RGBA', image.size, (255, 255, 255, 0))
        tile.putalpha(image.getchannel('A'))
        atlas.paste(tile, ((index % COLUMNS) * CELL, (index // COLUMNS) * CELL))
        records.append(dict(symbol=symbol, name=name, sha256=hashlib.sha256(raw).hexdigest()))
    ATLAS.parent.mkdir(parents=True, exist_ok=True)
    atlas.save(ATLAS, optimize=True)
    NOTICE.parent.mkdir(parents=True, exist_ok=True)
    NOTICE.write_text(
        f'Lucide icons\nhttps://github.com/lucide-icons/lucide\nCommit: {COMMIT}\n\n'
        'Selected unmodified SVG sources are retained in Tools/Presentation/Lucide/icons.\n'
        'The application uses a white, tintable raster atlas generated from these sources.\n\n'
        + (VENDOR / 'LICENSE').read_text(encoding='utf-8'), encoding='utf-8')
    manifest = dict(repository='https://github.com/lucide-icons/lucide', commit=COMMIT,
                    renderer='resvg-py 0.5.0', cell=CELL, columns=COLUMNS, rows=ROWS, icons=records,
                    atlas_sha256=hashlib.sha256(ATLAS.read_bytes()).hexdigest())
    (VENDOR / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    print(f'Generated {len(records)} Lucide icons: {ATLAS}')


if __name__ == '__main__':
    main()
