#!/usr/bin/env python3
"""Local RGB-only Grounding DINO worker, independent of ROS and simulation truth.

Runtime is deliberately offline: provision the pinned model before launching.
Use --image/--target/--description to inspect detections, or --serve for the RGB adapter.
"""

import argparse
import base64
from contextlib import nullcontext
import hashlib
from http.server import BaseHTTPRequestHandler, HTTPServer
import io
import json
import os
from pathlib import Path
import time


DETECTION_CONTRACT_VERSION = 2


class Detector:
    def __init__(self, config, device):
        os.environ['HF_HUB_OFFLINE'] = '1'
        os.environ['TRANSFORMERS_OFFLINE'] = '1'
        import torch
        from transformers import AutoProcessor, AutoModelForZeroShotObjectDetection

        self.torch, self.config, self.device = torch, config, device
        threads = config.get('cpu_threads', 2) if device == 'cpu' else 2
        if type(threads) is not int or not 1 <= threads <= 128:
            raise ValueError('cpu_threads must be an integer from 1 to 128')
        torch.set_num_threads(min(threads, os.cpu_count() or 1))
        options = dict(revision=config['revision'], local_files_only=True)
        self.processor = AutoProcessor.from_pretrained(config['model'], **options)
        self.model = (
            AutoModelForZeroShotObjectDetection.from_pretrained(config['model'], **options)
            .eval()
            .to(device)
        )

    def detect(self, image_data, target, request_id, description):
        from PIL import Image

        if not isinstance(target, str) or not target or len(target) > 64:
            raise ValueError('invalid target name')
        if not isinstance(description, str) or not description.strip() or len(description) > 2048:
            raise ValueError('invalid target description')
        spec = self.config.get('selection_overrides', {}).get(target, {})
        prompt = description
        if not isinstance(request_id, str) or not request_id or len(request_id) > 256:
            raise ValueError('invalid request identifier')
        with Image.open(io.BytesIO(image_data)) as source:
            if source.width * source.height > 4_000_000:
                raise ValueError('image exceeds 4 megapixels')
            image = source.convert('RGB')
        started = time.monotonic()
        options = {}
        if 'image_shortest_edge' in self.config:
            options['size'] = {
                'shortest_edge': self.config['image_shortest_edge'],
                'longest_edge': self.config['image_longest_edge'],
            }
        inputs = self.processor(images=image, text=prompt, return_tensors='pt', **options).to(
            self.device
        )
        precision = (
            self.torch.autocast('cuda', dtype=self.torch.float16)
            if self.device == 'cuda' and self.config.get('precision') == 'float16'
            else nullcontext()
        )
        with self.torch.inference_mode(), precision:
            outputs = self.model(**inputs)
        predictions = self.processor.post_process_grounded_object_detection(
            outputs,
            inputs.input_ids,
            threshold=0.25,
            text_threshold=0.25,
            target_sizes=[image.size[::-1]],
        )[0]
        boxes = []
        # The SDK description is the only text query. There is no second
        # target/label catalog or mixed distractor caption to keep in sync.
        for box, score, label in zip(
            predictions['boxes'].tolist(),
            predictions['scores'].tolist(),
            predictions['text_labels'],
        ):
            if score < spec.get('threshold', self.config['threshold']):
                continue
            x0, y0, x1, y1 = box
            x0, x1 = max(0.0, x0), min(float(image.width - 1), x1)
            y0, y1 = max(0.0, y0), min(float(image.height - 1), y1)
            if x1 - x0 < 2.0 or y1 - y0 < 2.0:
                continue
            if (x1 - x0) / image.width > spec.get('max_image_width_fraction', 1.0) or (
                y1 - y0
            ) / image.height > spec.get('max_image_height_fraction', 1.0):
                continue
            boxes.append({'pixel': [x0, y0, x1, y1], 'score': score, 'label': label})
        boxes.sort(key=lambda item: item['score'], reverse=True)
        return {
            'schema_version': DETECTION_CONTRACT_VERSION,
            'request_id': request_id,
            'target': target,
            'image_width': image.width,
            'image_height': image.height,
            'image_sha256': hashlib.sha256(image_data).hexdigest(),
            'boxes': boxes,
            'model': self.config['model'],
            'revision': self.config['revision'],
            'prompt': prompt,
            'latency_ms': round(1000 * (time.monotonic() - started)),
            'provider': 'offline_grounding_dino',
        }


def serve(detector, port):
    # Warm kernels before accepting a stamped camera request.
    from PIL import Image

    warm = io.BytesIO()
    Image.new('RGB', (1280, 720)).save(warm, format='PNG')
    detector.detect(warm.getvalue(), 'warmup', 'startup-warmup', 'an object.')

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            if self.path != '/health':
                super().log_message(format, *args)

        def do_GET(self):
            if self.path != '/health':
                self.send_error(404)
                return
            body = json.dumps(
                {
                    'ready': True,
                    'detection_contract_version': DETECTION_CONTRACT_VERSION,
                    'model': detector.config['model'],
                    'revision': detector.config['revision'],
                    'config_sha256': hashlib.sha256(
                        json.dumps(detector.config, sort_keys=True, separators=(',', ':')).encode()
                    ).hexdigest(),
                    'image_shortest_edge': detector.config.get('image_shortest_edge'),
                    'image_longest_edge': detector.config.get('image_longest_edge'),
                    'precision': detector.config.get('precision'),
                    'cpu_threads': detector.torch.get_num_threads(),
                    'device': detector.device,
                }
            ).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                # Health probes may expire while a detection occupies the
                # single worker. A closed client is not a detector failure.
                pass

        def do_POST(self):
            try:
                if self.path != '/detect':
                    raise ValueError('unknown endpoint')
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 8 * 1024 * 1024:
                    raise ValueError('invalid request size')
                request = json.loads(self.rfile.read(size))
                if request.get('schema_version') != DETECTION_CONTRACT_VERSION:
                    raise ValueError('unsupported detection contract')
                data = base64.b64decode(request['image_base64'], validate=True)
                response = detector.detect(
                    data, request['target'], request['request_id'], request['description']
                )
                status = 200
            except Exception as error:
                response, status = {'error': str(error)}, 400
            body = json.dumps(response).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass  # Caller timed out/canceled; never publish a ROS result here.

    with HTTPServer(('127.0.0.1', port), Handler) as server:
        print(f'Offline RGB grounding ready on 127.0.0.1:{port}', flush=True)
        server.serve_forever()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=None)
    parser.add_argument('--device', choices=['cpu', 'cuda'], default='cuda')
    parser.add_argument('--serve', action='store_true')
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--image', type=Path)
    parser.add_argument('--target')
    parser.add_argument('--description', help='the target description from the SDK catalog')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not args.serve and not (args.image and args.target and args.description):
        parser.error('provide --serve or --image, --target and --description')
    if args.config is None:
        from eldercare_delivery.runtime.paths import detector_config

        args.config = detector_config()
    detector = Detector(json.loads(args.config.read_text()), args.device)
    if args.serve:
        serve(detector, args.port)
    else:
        result = detector.detect(
            args.image.read_bytes(), args.target, 'offline-cli', args.description
        )
        data = json.dumps(result, indent=2) + '\n'
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(data)
        print(data)


if __name__ == '__main__':
    main()
