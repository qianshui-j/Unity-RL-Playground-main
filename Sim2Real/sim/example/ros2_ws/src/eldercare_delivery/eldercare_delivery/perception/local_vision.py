"""Connect local RGB detection to the unchanged robot grasp/localizer nodes."""

import base64
import hashlib
import json
import math
import threading
import time
from urllib.request import Request, urlopen

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PolygonStamped, Point32
from std_msgs.msg import Header
from x2_grasp.msg import GroundingCommand, GroundingResult
from .detector import DETECTION_CONTRACT_VERSION
from .image_qos import UNITY_IMAGE_QOS
from .targets import catalog_from_parameters


class LocalVision(Node):
    def __init__(self):
        super().__init__('local_vision')
        self.endpoint = self.declare_parameter('endpoint', 'http://127.0.0.1:8766/detect').value
        self.target_catalog = catalog_from_parameters(self)
        self.image = None
        self.pending = None
        self.busy = False
        self.create_subscription(
            Image, '/aima/hal/sensor/rgbd_head_front/rgb_image', self.on_image, UNITY_IMAGE_QOS
        )
        self.create_subscription(
            GroundingCommand, '/x2_grasp/grounding_target', self.on_request, 10
        )
        self.hold = self.create_publisher(Header, '/x2_grasp/grounding_image_stamp', 10)
        self.box = self.create_publisher(PolygonStamped, '/x2_rgbd_localizer/detection_bbox', 10)
        self.result = self.create_publisher(GroundingResult, '/x2_grasp/grounding_result', 10)

    def on_request(self, request):
        self.pending = request

    def on_image(self, image):
        if self.pending is None or self.busy:
            return
        request, self.pending = self.pending, None
        self.busy = True
        self.hold.publish(image.header)
        threading.Thread(target=self.detect, args=(request, image), daemon=True).start()

    def detect(self, request, image):
        began = time.monotonic()
        result = GroundingResult(
            request_id=request.request_id,
            target=request.target,
            image_stamp=image.header.stamp,
            frame_id=image.header.frame_id,
            image_width=image.width,
            image_height=image.height,
        )
        try:
            target = self.target_catalog.normalize(request.target)
            if target is None:
                raise ValueError('unknown grasp target: ' + request.target)
            description = self.target_catalog.spec(target).description
            result.target = target
            result.target_zh = description
            if image.encoding != 'rgb8':
                raise ValueError('expected RGB8 camera input')
            rows = np.frombuffer(bytes(image.data), np.uint8).reshape(image.height, image.step)
            pixels = rows[:, : image.width * 3].reshape(image.height, image.width, 3)
            ok, encoded = cv2.imencode('.jpg', cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR))
            if not ok:
                raise RuntimeError('image encoding failed')
            raw = encoded.tobytes()
            payload = dict(
                schema_version=DETECTION_CONTRACT_VERSION,
                request_id=request.request_id,
                target=target,
                description=description,
                image_base64=base64.b64encode(raw).decode(),
            )
            with urlopen(
                Request(
                    self.endpoint,
                    json.dumps(payload).encode(),
                    {'Content-Type': 'application/json'},
                ),
                timeout=10.0,
            ) as response:
                data = json.loads(response.read(1024 * 1024))
            if (
                not isinstance(data, dict)
                or data.get('schema_version') != DETECTION_CONTRACT_VERSION
                or data.get('request_id') != request.request_id
                or data.get('target') != target
                or data.get('prompt') != description
                or data.get('image_sha256') != hashlib.sha256(raw).hexdigest()
                or data.get('image_width') != image.width
                or data.get('image_height') != image.height
            ):
                raise ValueError('detector result does not match input image/request')
            boxes = data.get('boxes', [])
            if not isinstance(boxes, list) or any(
                not isinstance(box, dict)
                or type(box.get('score')) not in (int, float)
                or not math.isfinite(box['score'])
                or not 0.0 <= box['score'] <= 1.0
                for box in boxes
            ):
                raise ValueError('invalid detection confidence')
            if not boxes:
                raise RuntimeError('local detector found no target')
            pixel = max(boxes, key=lambda b: b['score'])['pixel']
            if len(pixel) != 4 or not all(math.isfinite(v) for v in pixel):
                raise ValueError('invalid bounding box')
            x0, y0, x1, y1 = pixel
            if not 0 <= x0 < x1 < image.width or not 0 <= y0 < y1 < image.height:
                raise ValueError('bounding box outside image')
            box = PolygonStamped(header=image.header)
            box.polygon.points = [
                Point32(x=float(x0), y=float(y0)),
                Point32(x=float(x1), y=float(y1)),
            ]
            self.box.publish(box)
            result.success, result.box_count = True, len(boxes)
            result.bbox_selection = 'highest_confidence_local_test'
        except Exception as error:
            result.error = str(error)
        finally:
            result.latency_ms = (time.monotonic() - began) * 1000
            self.result.publish(result)
            self.busy = False


def main():
    rclpy.init()
    node = LocalVision()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
