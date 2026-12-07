"""Check the packaged map against the pre-existing Nav2 raster and export metadata."""
import hashlib
import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest
import zlib


TOOLS = Path(__file__).resolve().parents[1]
REPOSITORY = TOOLS.parents[2]
SOURCE = REPOSITORY / "Sim2Real/sim/example/ros2_ws/src/eldercare_delivery/maps/eldercare_static"
PACKAGED = REPOSITORY / "GeWu-X2/Assets/StreamingAssets/AimdkMaps"
spec = importlib.util.spec_from_file_location("existing_map_importer", TOOLS / "import_existing_map.py")
importer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(importer)


class ExistingMapTests(unittest.TestCase):
    def test_packaged_grid_png_and_existing_pgm_are_identical(self) -> None:
        definition = json.loads((PACKAGED / "eldercare.json").read_text(encoding="utf-8"))
        pgm = (SOURCE / "eldercare.pgm").read_bytes()
        # Independent of the importer's parser: validate this known export's complete P5 header.
        header = b"P5\n# Generated from Unity scene colliders\n82 122\n255\n"
        self.assertTrue(pgm.startswith(header))
        raster = pgm[len(header):]
        width, height = definition["width"], definition["height"]
        self.assertEqual(len(raster), width * height)
        expected = []
        for row in range(height - 1, -1, -1):
            expected.extend({0: 100, 205: -1, 254: 0}[p] for p in raster[row * width:(row + 1) * width])
        self.assertEqual(definition["cells"], expected)
        self.assertEqual(definition["sourcePgmSha256"], hashlib.sha256(pgm).hexdigest())
        png = (PACKAGED / definition["image"]).read_bytes()
        self.assertEqual(definition["imageSha256"], hashlib.sha256(png).hexdigest())
        self.assertEqual(png[:8], b"\x89PNG\r\n\x1a\n")
        self.assertEqual(struct.unpack(">II", png[16:24]), (width, height))
        offset, compressed = 8, b""
        while offset < len(png):
            length = struct.unpack(">I", png[offset:offset + 4])[0]
            kind = png[offset + 4:offset + 8]
            payload = png[offset + 8:offset + 8 + length]
            crc = struct.unpack(">I", png[offset + 8 + length:offset + 12 + length])[0]
            self.assertEqual(zlib.crc32(kind + payload) & 0xFFFFFFFF, crc)
            if kind == b"IDAT":
                compressed += payload
            offset += length + 12
        decoded = zlib.decompress(compressed)
        self.assertEqual(len(decoded), (width + 1) * height)
        self.assertEqual(b"".join(decoded[row * (width + 1) + 1:(row + 1) * (width + 1)]
                                  for row in range(height)), raster)

    def test_import_is_reproducible_and_preserves_metadata(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            importer.import_map(SOURCE, output, 1, 2)
            for name in ("eldercare.json", "eldercare.png", "grid_map_info.txt"):
                self.assertEqual((output / name).read_bytes(), (PACKAGED / name).read_bytes())
        definition = json.loads((PACKAGED / "eldercare.json").read_text(encoding="utf-8"))
        self.assertEqual(definition["origin"], {"x": -2.04999995, "y": -3.04999995, "z": 0})
        self.assertEqual(definition["resolution"], 0.05)
        lines = (PACKAGED / "grid_map_info.txt").read_text().splitlines()
        self.assertEqual(float(lines[0]), 20)
        u, v = map(float, lines[1].split())
        # The SDK formula must map the recorded pixel origin back to map (0,0).
        self.assertAlmostEqual((u + 0.5) * definition["resolution"] + definition["origin"]["x"], 0)
        self.assertAlmostEqual((definition["height"] - v - 0.5) * definition["resolution"]
                               + definition["origin"]["y"], 0)


if __name__ == "__main__":
    unittest.main()
