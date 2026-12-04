import io
import json

import pytest


from eldercare_delivery.runtime import supervisor as MODULE


@pytest.mark.parametrize(
    'changed',
    [{}, {'image_shortest_edge': 480}, {'prompt': 'different targets'}, {'revision': 'different'}],
)
def test_reused_worker_must_match_full_detector_configuration(monkeypatch, changed):
    actual = {'model': 'pinned', 'revision': 'fixed', 'image_shortest_edge': 640, 'prompt': 'cup'}
    response = {
        'ready': True,
        'detection_contract_version': MODULE.DETECTION_CONTRACT_VERSION,
        **actual,
        'config_sha256': MODULE.configuration_sha256(actual),
    }
    monkeypatch.setattr(
        MODULE, 'urlopen', lambda *_, **__: io.BytesIO(json.dumps(response).encode())
    )
    assert MODULE.health(8766, actual | changed) == (not changed)


def test_old_worker_without_configuration_proof_is_rejected(monkeypatch):
    config = {'model': 'pinned', 'revision': 'fixed'}
    monkeypatch.setattr(
        MODULE,
        'urlopen',
        lambda *_, **__: io.BytesIO(json.dumps({'ready': True, **config}).encode()),
    )
    assert not MODULE.health(8766, config)


@pytest.mark.parametrize('version', [None, 1, 3])
def test_worker_with_another_description_contract_is_rejected(monkeypatch, version):
    config = {'model': 'pinned', 'revision': 'fixed'}
    response = {
        'ready': True,
        **config,
        'config_sha256': MODULE.configuration_sha256(config),
        'detection_contract_version': version,
    }
    monkeypatch.setattr(
        MODULE, 'urlopen', lambda *_, **__: io.BytesIO(json.dumps(response).encode())
    )
    assert not MODULE.health(8766, config)


@pytest.mark.parametrize('response', [[], None, True, 'ready', 42])
def test_unrelated_health_response_cannot_crash_operator_readiness(monkeypatch, response):
    monkeypatch.setattr(
        MODULE, 'urlopen', lambda *_, **__: io.BytesIO(json.dumps(response).encode())
    )
    assert not MODULE.health(8775, {'model': 'pinned', 'revision': 'fixed'})
