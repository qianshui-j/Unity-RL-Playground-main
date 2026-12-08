"""Unit tests for OpenAI multimodal tool-calling grasp backend."""

import base64
import json
from types import SimpleNamespace

import numpy as np
import pytest

from eldercare_delivery.workflow.llm_grasp_agent import (
    OpenAIConfig,
    OpenAIGraspAgent,
    load_openai_config,
    parse_key_file,
)
from eldercare_delivery.workflow.llm_grasp_tools import (
    draw_coordinate_grid,
    encode_rgb_jpeg_base64,
    project_rgb_pixel_to_camera_3d,
    refine_object_centroid_in_base_link,
)


def test_parse_key_file_supports_raw_and_dotenv_formats(tmp_path):
    raw_file = tmp_path / 'raw.txt'
    raw_file.write_text('  sk-test-raw-12345  \n', encoding='utf-8')
    assert parse_key_file(raw_file) == {'OPENAI_API_KEY': 'sk-test-raw-12345'}

    env_file = tmp_path / 'env.txt'
    env_file.write_text(
        '# comment\n'
        'OPENAI_API_KEY="sk-test-env-67890"\n'
        'OPENAI_BASE_URL=https://relay.example.com/v1/\n'
        'OPENAI_MODEL=gpt-4o\n',
        encoding='utf-8',
    )
    parsed = parse_key_file(env_file)
    assert parsed['OPENAI_API_KEY'] == 'sk-test-env-67890'
    assert parsed['OPENAI_BASE_URL'] == 'https://relay.example.com/v1/'
    assert parsed['OPENAI_MODEL'] == 'gpt-4o'


def test_load_openai_config_prefers_env_over_file(tmp_path, monkeypatch):
    key_file = tmp_path / 'key.txt'
    key_file.write_text('sk-from-file\n', encoding='utf-8')
    monkeypatch.delenv('OPENAI_API_KEY', raising=False)
    monkeypatch.delenv('OPENAI_BASE_URL', raising=False)
    monkeypatch.delenv('OPENAI_MODEL', raising=False)

    cfg = load_openai_config(key_file=key_file)
    assert cfg.api_key == 'sk-from-file'
    assert cfg.model == 'gpt-4o'
    assert cfg.base_url == 'https://api.openai.com/v1'

    monkeypatch.setenv('OPENAI_API_KEY', 'sk-from-env')
    monkeypatch.setenv('OPENAI_MODEL', 'gpt-4.1')
    cfg2 = load_openai_config(key_file=key_file)
    assert cfg2.api_key == 'sk-from-env'
    assert cfg2.model == 'gpt-4.1'


def test_project_rgb_pixel_maps_across_different_rgb_and_depth_intrinsics():
    # RGB 640x360 vs Depth 640x400 with distinct focal lengths & principal points
    rgb_info = SimpleNamespace(k=[300.0, 0.0, 320.0, 0.0, 265.0, 180.0, 0.0, 0.0, 1.0])
    depth_info = SimpleNamespace(k=[320.0, 0.0, 320.0, 0.0, 315.0, 200.0, 0.0, 0.0, 1.0])
    depth_m = np.full((400, 640), 0.90, dtype=np.float32)
    # Place foreground object patch at depth coords corresponding to RGB (470, 233)
    # x_norm = (470 - 320)/300 = +0.50 -> u_d = 320 + 160 = 480
    # y_norm = (233 - 180)/265 = +0.20 -> v_d = 200 + 63 = 263
    depth_m[250:276, 465:495] = 0.62

    pt, z_val, depth_uv = project_rgb_pixel_to_camera_3d(
        470.0, 233.0, rgb_info, depth_m, depth_info, bbox=[440, 210, 500, 256]
    )
    assert depth_uv == (480, 263)
    assert z_val == pytest.approx(0.62, abs=1e-3)
    assert pt[0] == pytest.approx(0.50 * 0.62, abs=1e-3)
    assert pt[1] == pytest.approx(0.20 * 0.62, abs=1e-3)
    assert pt[2] == pytest.approx(0.62, abs=1e-3)


def test_refine_object_centroid_snaps_to_nearest_foreground_cluster():
    import pinocchio as pin

    # Optical camera facing +X_base: x_base = z_cam, y_base = -x_cam, z_base = 0.25 - y_cam
    rot = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    tf_se3 = pin.SE3(rot, np.array([0.0, 0.0, 0.25]))
    rgb_info = SimpleNamespace(k=[300.0, 0.0, 320.0, 0.0, 300.0, 180.0, 0.0, 0.0, 1.0])
    depth_info = SimpleNamespace(k=[300.0, 0.0, 320.0, 0.0, 300.0, 200.0, 0.0, 0.0, 1.0])
    depth_m = np.full((400, 640), 1.20, dtype=np.float32)
    # Place a foreground object centered at depth (u=440, v=240), depth=0.45 m
    # -> x_cam = +0.18 -> y_base = -0.18, y_cam = +0.06 -> z_base = 0.19 (above table)
    depth_m[225:255, 428:452] = 0.45

    # Click 20 px off-center at RGB (420, 220) -> still snaps to true foreground cluster
    pt_base, z_val, refined_uv, refined = refine_object_centroid_in_base_link(
        420.0, 220.0, rgb_info, depth_m, depth_info, tf_se3
    )
    assert refined is True
    assert z_val == pytest.approx(0.45, abs=1e-3)
    assert abs(refined_uv[0] - 440) <= 2
    assert pt_base[1] == pytest.approx(-0.18, abs=0.01)
    assert 0.46 <= pt_base[0] <= 0.48


def test_coordinate_grid_and_jpeg_encoding():
    rgb = np.zeros((360, 640, 3), dtype=np.uint8)
    annotated = draw_coordinate_grid(rgb, step=80)
    assert annotated.shape == rgb.shape
    assert annotated.sum() > 0
    b64 = encode_rgb_jpeg_base64(annotated)
    decoded = base64.b64decode(b64)
    assert decoded[:2] == b'\xff\xd8'


class _StubTools:
    def __init__(self, fail_first_grip: bool = False):
        self.holding_confirmed = False
        self.fail_first_grip = fail_first_grip
        self.grip_calls = 0
        self.calls = []

    def look(self, **_kwargs):
        self.calls.append('look')
        return {
            'success': True,
            'image_width': 640,
            'image_height': 360,
            'target': 'cup',
            'image_base64': 'ZmFrZS1qcGVn',
        }

    def grasp(self, *, u, v, **_kwargs):
        self.calls.append(('grasp', u, v))
        return {'success': True, 'planned_ee_xyz': [0.31, -0.25, 0.145]}

    def gripper(self, *, action, **_kwargs):
        self.calls.append(('gripper', action))
        self.grip_calls += 1
        if self.fail_first_grip and self.grip_calls == 1:
            return {'success': False, 'holding': False, 'message': 'missed, retry'}
        self.holding_confirmed = True
        return {'success': True, 'holding': True, 'ready_for_carry': True}


class _StubOpenAIClient:
    def __init__(self, responses):
        self.config = OpenAIConfig(api_key='sk-secret-do-not-leak', model='gpt-4o')
        self.responses = list(responses)
        self.seen_messages = []

    def complete(self, messages, _tools):
        self.seen_messages.append(list(messages))
        return self.responses.pop(0)


def _tool_response(call_id, name, args_dict):
    return {
        'choices': [
            {
                'message': {
                    'role': 'assistant',
                    'content': None,
                    'tool_calls': [
                        {
                            'id': call_id,
                            'type': 'function',
                            'function': {'name': name, 'arguments': json.dumps(args_dict)},
                        }
                    ],
                }
            }
        ],
        'usage': {'prompt_tokens': 100, 'completion_tokens': 20, 'total_tokens': 120},
    }


def test_openai_agent_closed_loop_with_retry_and_redaction():
    tools = _StubTools(fail_first_grip=True)
    client = _StubOpenAIClient(
        [
            _tool_response('c1', 'look', {}),
            _tool_response('c2', 'grasp', {'u': 300, 'v': 210}),
            _tool_response('c3', 'gripper', {'action': 'close'}),
            _tool_response('c4', 'look', {}),
            _tool_response('c5', 'grasp', {'u': 312, 'v': 215}),
            _tool_response('c6', 'gripper', {'action': 'close'}),
        ]
    )
    agent = OpenAIGraspAgent(tools, client, max_turns=8)
    result = agent.run('cup')

    assert result['success'] is True
    assert result['turns'] == 6
    assert result['usage']['total_tokens'] == 720
    assert tools.calls == [
        'look',
        ('grasp', 300.0, 210.0),
        ('gripper', 'close'),
        'look',
        ('grasp', 312.0, 215.0),
        ('gripper', 'close'),
    ]
    serialized = json.dumps(result)
    assert 'sk-secret-do-not-leak' not in serialized
    assert 'ZmFrZS1qcGVn' not in serialized
