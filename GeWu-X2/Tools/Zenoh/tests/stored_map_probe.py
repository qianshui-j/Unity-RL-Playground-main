"""Query the standalone Player's AIMDK map service using only ROS 2 interfaces."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import time

import rclpy
from aimdk_msgs.srv import GetStoredMapByName


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--map-name", default="eldercare")
    parser.add_argument("--windows-bridge", action="store_true")
    parser.add_argument("--repeat", type=int, default=3)
    parser.add_argument("--expect-code", type=int, choices=(0, 2), default=0,
                        help="Use 2 only when deliberately testing an unavailable/corrupt catalog.")
    args = parser.parse_args()
    configuration = "cyclonedds-windows.xml" if args.windows_bridge else "cyclonedds.xml"
    os.environ["CYCLONEDDS_URI"] = str(
        Path(__file__).resolve().parents[3] / "Assets/StreamingAssets/ZenohBridge" / configuration)
    report = {"passed": False, "map_name": args.map_name, "expected_code": args.expect_code, "queries": []}
    rclpy.init()
    node = rclpy.create_node("x02_stored_map_probe")
    client = node.create_client(GetStoredMapByName, "/aimdk_5Fmsgs/srv/GetStoredMapByName")

    def call(name: str):
        if not client.wait_for_service(timeout_sec=30):
            raise TimeoutError("GetStoredMapByName discovery")
        future = client.call_async(GetStoredMapByName.Request(map_name=name))
        deadline = time.monotonic() + 15
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not future.done():
            raise TimeoutError("GetStoredMapByName response")
        return future.result()

    try:
        if args.expect_code != 0:
            for name in (args.map_name, "__unknown_x02_map__"):
                response = call(name)
                assert response.code == args.expect_code
                assert response.map_id == 0 and not len(response.data)
            report["unavailable_catalog_rejected"] = True
            report["passed"] = True
            print("PASS standalone AIMDK corrupt/unavailable catalog fails without returning a map.")
            return
        signature = None
        for _ in range(max(2, args.repeat)):
            response = call(args.map_name)
            assert response.code == 0, f"map unavailable: code={response.code}"
            info = response.map_info
            assert response.header.frame_id == "map"
            assert response.map_id > 0 and response.map_version > 0
            assert info.width > 0 and info.height > 0 and info.resolution > 0
            assert math.isfinite(info.resolution)
            assert len(response.data) == info.width * info.height
            assert set(response.data).issubset({-1, 0, 100}) and 0 in response.data
            assert response.map_path.endswith(".png")
            assert not any((response.navi_points, response.qr_points, response.hr_points,
                            response.paths, response.regions))
            current = {
                "map_id": response.map_id, "map_version": response.map_version,
                "width": info.width, "height": info.height, "resolution": info.resolution,
                "origin": {
                    "position": [info.origin.position.x, info.origin.position.y, info.origin.position.z],
                    "orientation": [info.origin.orientation.x, info.origin.orientation.y,
                                    info.origin.orientation.z, info.origin.orientation.w],
                },
                "data_sha256": hashlib.sha256(bytes(value & 255 for value in response.data)).hexdigest(),
                "map_path": response.map_path,
                "free_cells": sum(value == 0 for value in response.data),
                "occupied_cells": sum(value == 100 for value in response.data),
                "unknown_cells": sum(value == -1 for value in response.data),
            }
            if signature is not None:
                assert current == signature, "map identity or content changed between requests"
            signature = current
            report["queries"].append(current)
        unknown_names = ["", "__unknown_x02_map__"]
        if args.map_name.swapcase() != args.map_name:
            unknown_names.append(args.map_name.swapcase())
        for name in unknown_names:
            response = call(name)
            assert response.code != 0 and response.map_id == 0 and len(response.data) == 0
        report["unknown_names_rejected"] = True
        report["passed"] = True
        print("PASS standalone AIMDK stored map query, stable identity/grid and unknown names.")
    except Exception as error:
        report["error"] = repr(error)
        raise
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
