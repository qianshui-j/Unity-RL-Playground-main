"""A new SDK target can be detected without another worker catalog."""

from contextlib import nullcontext
import io
from types import SimpleNamespace

from PIL import Image
import pytest

from eldercare_delivery.perception.detector import Detector, DETECTION_CONTRACT_VERSION


def detector():
    worker = object.__new__(Detector)
    worker.config = {'threshold': 0.45, 'model': 'pinned', 'revision': 'fixed'}
    worker.device = 'cpu'
    worker.torch = SimpleNamespace(inference_mode=nullcontext)
    seen = []

    class Inputs(dict):
        input_ids = 'tokens'

        def to(self, _device):
            return self

    class Processor:
        def __call__(self, **options):
            seen.append(options['text'])
            return Inputs()

        def post_process_grounded_object_detection(self, *_args, **_kwargs):
            return [
                {
                    'boxes': SimpleNamespace(tolist=lambda: [[2, 3, 8, 9], [0, 0, 15, 11]]),
                    'scores': SimpleNamespace(tolist=lambda: [0.7, 0.3]),
                    'text_labels': ['custom object', 'low confidence'],
                }
            ]

    worker.processor = Processor()
    worker.model = lambda **_kwargs: None
    raw = io.BytesIO()
    Image.new('RGB', (16, 12)).save(raw, format='PNG')
    return worker, seen, raw.getvalue()


def test_worker_uses_description_without_a_second_target_or_label_catalog():
    worker, seen, raw = detector()
    result = worker.detect(raw, 'new_sdk_target', 'request', 'a custom object.')
    assert seen == ['a custom object.']
    assert result['target'] == 'new_sdk_target'
    assert result['prompt'] == 'a custom object.'
    assert result['schema_version'] == DETECTION_CONTRACT_VERSION
    assert result['boxes'] == [{'pixel': [2, 3, 8, 9], 'score': 0.7, 'label': 'custom object'}]


def test_sparse_selection_overrides_preserve_target_specific_geometry_filter():
    worker, _seen, raw = detector()
    worker.config['selection_overrides'] = {'new_sdk_target': {'max_image_width_fraction': 0.25}}
    assert worker.detect(raw, 'new_sdk_target', 'request', 'a custom object.')['boxes'] == []


@pytest.mark.parametrize('description', [None, '', '   ', 'x' * 2049])
def test_worker_rejects_missing_or_invalid_description_before_inference(description):
    worker, seen, raw = detector()
    with pytest.raises(ValueError, match='target description'):
        worker.detect(raw, 'new_sdk_target', 'request', description)
    assert seen == []
