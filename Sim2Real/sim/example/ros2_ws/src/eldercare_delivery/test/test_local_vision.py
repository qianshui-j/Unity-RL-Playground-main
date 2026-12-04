"""The adapter sends SDK identity and description, with stamped result correlation."""

import base64
import hashlib
import io
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from sensor_msgs.msg import Image
from x2_grasp.msg import GroundingCommand
from x2_grasp.target_catalog import build_target_catalog

from eldercare_delivery.perception import local_vision as module


def adapter():
    vision = object.__new__(module.LocalVision)
    # Deliberately non-production names prove this is driven by the SDK catalog.
    vision.target_catalog = build_target_catalog(
        ['medicinebottle', 'medicinebox', 'milk', 'configured_target'],
        [
            'an orange medicine bottle.',
            'an upright medicine box.',
            'a white milk bottle.',
            'a vase.',
        ],
        ['bottle=medicinebottle', 'bread=medicinebox', 'custom=configured_target'],
    )
    vision.endpoint = 'http://detector/detect'
    vision.result = SimpleNamespace(publish=Mock())
    vision.box = SimpleNamespace(publish=Mock())
    vision.busy = True
    return vision


@pytest.mark.parametrize(
    ('requested', 'canonical'),
    [
        ('medicinebottle', 'medicinebottle'),
        ('milk', 'milk'),
        ('bottle', 'medicinebottle'),
        ('bread', 'medicinebox'),
        ('custom', 'configured_target'),
    ],
)
def test_adapter_uses_catalog_description_for_every_target(monkeypatch, requested, canonical):
    vision = adapter()
    payloads = []

    def respond(request, **_options):
        payload = json.loads(request.data)
        payloads.append(payload)
        raw = base64.b64decode(payload['image_base64'])
        return io.BytesIO(
            json.dumps(
                {
                    'schema_version': module.DETECTION_CONTRACT_VERSION,
                    'request_id': payload['request_id'],
                    'target': payload['target'],
                    'prompt': payload['description'],
                    'image_sha256': hashlib.sha256(raw).hexdigest(),
                    'image_width': 16,
                    'image_height': 12,
                    'boxes': [{'pixel': [1.0, 2.0, 6.0, 8.0], 'score': 0.7}],
                }
            ).encode()
        )

    monkeypatch.setattr(module, 'urlopen', respond)
    image = Image(width=16, height=12, step=48, encoding='rgb8', data=[0] * 576)
    image.header.frame_id = 'camera'
    vision.detect(GroundingCommand(request_id='request', target=requested), image)
    assert payloads[0]['target'] == canonical
    assert payloads[0]['description'] == vision.target_catalog.spec(canonical).description
    result = vision.result.publish.call_args.args[0]
    assert result.success
    assert result.target == canonical
    assert result.target_zh == payloads[0]['description']
    assert result.image_stamp == image.header.stamp
    assert vision.box.publish.call_args.args[0].header == image.header
    assert vision.busy is False


@pytest.mark.parametrize(
    'mismatch',
    [
        {'schema_version': 1},
        {'target': 'medicinebottle'},
        {'prompt': 'a different target description'},
        {'image_sha256': 'another image'},
        {'request_id': 'another request'},
        *[
            {'boxes': [{'pixel': [1.0, 2.0, 6.0, 8.0], 'score': score}]}
            for score in (float('nan'), float('inf'), -0.1, 1.1, 'invalid', None, True)
        ],
        {'boxes': {}},
    ],
)
def test_adapter_rejects_uncorrelated_or_invalid_detection(monkeypatch, mismatch):
    vision = adapter()

    def respond(request, **_options):
        payload = json.loads(request.data)
        body = {
            'schema_version': module.DETECTION_CONTRACT_VERSION,
            'target': payload['target'],
            'request_id': payload['request_id'],
            'prompt': payload['description'],
            'image_sha256': hashlib.sha256(base64.b64decode(payload['image_base64'])).hexdigest(),
            'image_width': 16,
            'image_height': 12,
            'boxes': [{'pixel': [1.0, 2.0, 6.0, 8.0], 'score': 0.7}],
        }
        return io.BytesIO(json.dumps(body | mismatch).encode())

    monkeypatch.setattr(module, 'urlopen', respond)
    image = Image(width=16, height=12, step=48, encoding='rgb8', data=[0] * 576)
    vision.detect(GroundingCommand(request_id='request', target='milk'), image)
    assert not vision.result.publish.call_args.args[0].success
    vision.box.publish.assert_not_called()


def test_unknown_target_never_contacts_detector(monkeypatch):
    vision = adapter()
    send = Mock(side_effect=AssertionError('unknown target must be rejected before HTTP'))
    monkeypatch.setattr(module, 'urlopen', send)
    vision.detect(GroundingCommand(request_id='request', target='unknown'), Image())
    assert not vision.result.publish.call_args.args[0].success
    send.assert_not_called()
