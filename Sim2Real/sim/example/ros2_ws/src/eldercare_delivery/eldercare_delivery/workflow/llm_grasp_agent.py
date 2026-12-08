#!/usr/bin/env python3
"""OpenAI multimodal tool-calling agent for closed-loop tabletop grasping.

Implements the "look -> decide -> execute -> verify/retry" loop using standard
OpenAI Chat Completions REST API (via requests, zero extra pip installs).
Secrets are loaded strictly from environment variables or out-of-repo local files
and are never logged or written to artifacts.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import json
import os
from pathlib import Path
import time
from typing import Any

import requests

from .llm_grasp_tools import TARGET_DESCRIPTIONS_EN


DEFAULT_OPENAI_BASE_URL = 'https://api.openai.com/v1'
DEFAULT_OPENAI_MODEL = 'gpt-4o'
DEFAULT_KEY_FILES = (
    Path.home() / '.config/x2-sim/openai_api_key.txt',
    Path('/mnt/e/Unity-X2-Local/openai_api_key.txt'),
    Path('E:/Unity-X2-Local/openai_api_key.txt'),
)

TOOL_SCHEMAS: list[dict[str, Any]] = [
    {
        'type': 'function',
        'function': {
            'name': 'look',
            'description': (
                'Capture a fresh RGB image from the robot head camera with a labeled pixel '
                'coordinate grid (u horizontal 0..W-1, v vertical 0..H-1) and return current '
                'arm/gripper telemetry. Always call look() first before grasping, and again '
                'after any failed grasp or backoff.'
            ),
            'parameters': {
                'type': 'object',
                'properties': {
                    'head_yaw': {
                        'type': 'number',
                        'description': 'Optional head yaw angle in radians (default 0.0).',
                    },
                    'head_pitch': {
                        'type': 'number',
                        'description': 'Optional head pitch angle in radians (default 0.0).',
                    },
                },
                'additionalProperties': False,
            },
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'grasp',
            'description': (
                'Move the right arm gripper to surround the target object located at pixel '
                '(u, v) in the latest look() image. Optionally include tight bounding box '
                '[x0, y0, x1, y1] around the target object body for robust depth estimation, '
                'and small metric offsets (x_offset_m, y_offset_m, z_offset_m) on retries.'
            ),
            'parameters': {
                'type': 'object',
                'properties': {
                    'u': {
                        'type': 'number',
                        'description': 'Horizontal pixel coordinate (0..width-1) of target center.',
                    },
                    'v': {
                        'type': 'number',
                        'description': 'Vertical pixel coordinate (0..height-1) of target center.',
                    },
                    'bbox': {
                        'type': 'array',
                        'items': {'type': 'number'},
                        'minItems': 4,
                        'maxItems': 4,
                        'description': 'Optional [x0, y0, x1, y1] pixel box of the target object.',
                    },
                    'x_offset_m': {
                        'type': 'number',
                        'description': 'Optional forward adjustment in meters [-0.05, 0.05].',
                    },
                    'y_offset_m': {
                        'type': 'number',
                        'description': 'Optional left(+)/right(-) adjustment in meters [-0.05, 0.05].',
                    },
                    'z_offset_m': {
                        'type': 'number',
                        'description': 'Optional up(+)/down(-) adjustment in meters [-0.04, 0.04].',
                    },
                },
                'required': ['u', 'v'],
                'additionalProperties': False,
            },
        },
    },
    {
        'type': 'function',
        'function': {
            'name': 'gripper',
            'description': (
                'Control the right gripper. Use action="close" after grasp() succeeds to close '
                'on the object, verify physical holding contact, lift vertically, and retract '
                'to carry pose. Use action="open" to release.'
            ),
            'parameters': {
                'type': 'object',
                'properties': {
                    'action': {
                        'type': 'string',
                        'enum': ['open', 'close', 'set'],
                        'description': 'Gripper command action.',
                    },
                    'position': {
                        'type': 'number',
                        'description': 'Optional opening in [0.0 closed .. 1.0 open]. Default 0.10 on close, 1.0 on open.',
                    },
                    'lift_after_close': {
                        'type': 'boolean',
                        'description': 'When closing, lift and retract into carry pose if held (default true).',
                    },
                },
                'required': ['action'],
                'additionalProperties': False,
            },
        },
    },
]

SYSTEM_PROMPT = """You are the manipulation controller for a humanoid robot (X2) standing directly in front of a workstation table.
Your job is to pick up the requested target object with the right arm using ONLY the provided tools: look, grasp, and gripper.

Rules:
1. Always call look() first to inspect the table. The image has yellow pixel grid intersections labeled directly with "u,v" (u increases left->right 0..639, v increases top->bottom 0..359). Because the robot picks with its RIGHT arm, the target object on the right side of the robot usually appears at u > 360 (right half of the image).
2. There may be distractor objects on the same table (e.g. a blue canister/tin, a red mug, a green box, a blue book, or another task object like an orange medicine bottle next to a transparent cup). Carefully identify the EXACT requested target object by color, shape, and transparency—NEVER select a distractor!
3. Read the nearest "u,v" grid intersection labels printed right beside the target object, then aim (u, v) at the exact center of the target object's main body (and provide its tight bbox [x0, y0, x1, y1]) when calling grasp().
4. Immediately after grasp() returns success=true, call gripper(action="close", lift_after_close=true).
5. When gripper() returns ready_for_carry=true and holding=true, stop calling tools and reply with a concise completion summary.
6. If grasp() or gripper() fails, call look() again—a magenta X labeled PREV(u,v) marks your previous pixel! Compare PREV(u,v) visually against the actual target object and shift (u, v) directly onto the target center before retrying.
"""


@dataclass(frozen=True)
class OpenAIConfig:
    api_key: str
    base_url: str = DEFAULT_OPENAI_BASE_URL
    model: str = DEFAULT_OPENAI_MODEL
    timeout_sec: float = 20.0
    max_turns: int = 10
    max_wall_sec: float = 75.0


def parse_key_file(path: Path) -> dict[str, str]:
    """Parse either a single-line API key file or KEY=VALUE lines."""
    raw = path.read_text(encoding='utf-8-sig').strip()
    parsed: dict[str, str] = {}
    for line in raw.splitlines():
        text = line.strip()
        if not text or text.startswith('#'):
            continue
        if '=' in text:
            key, value = text.split('=', 1)
            parsed[key.strip()] = value.strip().strip('"').strip("'")
        elif 'OPENAI_API_KEY' not in parsed:
            parsed['OPENAI_API_KEY'] = text
    return parsed


def load_openai_config(
    *,
    key_file: str | Path | None = None,
    model_override: str | None = None,
    base_url_override: str | None = None,
) -> OpenAIConfig:
    """Resolve OpenAI API credentials from env vars or out-of-repo local key files."""
    file_values: dict[str, str] = {}
    candidates: list[Path] = []
    if key_file:
        candidates.append(Path(key_file))
    env_file = os.environ.get('OPENAI_API_KEY_FILE')
    if env_file:
        candidates.append(Path(env_file))
    candidates.extend(DEFAULT_KEY_FILES)

    for candidate in candidates:
        try:
            if candidate.is_file():
                file_values = parse_key_file(candidate)
                if file_values.get('OPENAI_API_KEY'):
                    break
        except OSError:
            continue

    api_key = (os.environ.get('OPENAI_API_KEY') or file_values.get('OPENAI_API_KEY') or '').strip()
    if not api_key:
        raise RuntimeError(
            'OpenAI API key not found. Set OPENAI_API_KEY or place key at '
            'E:\\Unity-X2-Local\\openai_api_key.txt (/mnt/e/Unity-X2-Local/openai_api_key.txt).'
        )

    base_url = (
        base_url_override
        or os.environ.get('OPENAI_BASE_URL')
        or file_values.get('OPENAI_BASE_URL')
        or DEFAULT_OPENAI_BASE_URL
    ).strip().rstrip('/')
    model = (
        model_override
        or os.environ.get('OPENAI_MODEL')
        or file_values.get('OPENAI_MODEL')
        or DEFAULT_OPENAI_MODEL
    ).strip()
    return OpenAIConfig(api_key=api_key, base_url=base_url, model=model)


def openai_credentials_available(key_file: str | Path | None = None) -> bool:
    try:
        load_openai_config(key_file=key_file)
        return True
    except RuntimeError:
        return False


class OpenAIChatClient:
    """Minimal REST client for OpenAI Chat Completions with tool calling."""

    def __init__(self, config: OpenAIConfig, session: requests.Session | None = None) -> None:
        self.config = config
        self.session = session or requests.Session()

    def complete(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> dict[str, Any]:
        url = f'{self.config.base_url}/chat/completions'
        headers = {
            'Authorization': f'Bearer {self.config.api_key}',
            'Content-Type': 'application/json',
        }
        payload = {
            'model': self.config.model,
            'messages': messages,
            'tools': tools,
            'tool_choice': 'auto',
            'temperature': 0.0,
            'max_tokens': 512,
        }
        last_error: Exception | None = None
        for attempt in range(3):
            try:
                response = self.session.post(
                    url,
                    headers=headers,
                    json=payload,
                    timeout=self.config.timeout_sec,
                )
                if response.status_code in (429, 500, 502, 503, 504) and attempt < 2:
                    time.sleep(1.0 * (attempt + 1))
                    continue
                if not response.ok:
                    raise RuntimeError(
                        f'OpenAI API error HTTP {response.status_code}: {response.text[:300]}'
                    )
                return response.json()
            except requests.RequestException as error:
                last_error = error
                if attempt < 2:
                    time.sleep(1.0 * (attempt + 1))
                    continue
                raise RuntimeError(f'OpenAI API request failed: {error}') from error
        raise RuntimeError(f'OpenAI API failed after retries: {last_error}')


class OpenAIGraspAgent:
    """Runs the closed-loop look -> grasp -> gripper conversation for one target."""

    def __init__(
        self,
        tools_executor,
        client: OpenAIChatClient,
        *,
        max_turns: int = 8,
        max_wall_sec: float = 75.0,
        event_recorder=None,
        spin_callback=None,
        cancel_requested=None,
    ) -> None:
        self.tools = tools_executor
        self.client = client
        self.max_turns = max(1, int(max_turns))
        self.max_wall_sec = max(10.0, float(max_wall_sec))
        self.event_recorder = event_recorder
        self.spin_callback = spin_callback
        self.cancel_requested = cancel_requested

    def _complete_nonblocking(
        self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]
    ) -> dict[str, Any]:
        if self.spin_callback is None:
            return self.client.complete(messages, tools)
        with ThreadPoolExecutor(max_workers=1) as pool:
            future = pool.submit(self.client.complete, messages, tools)
            while not future.done():
                self.spin_callback()
                if self.cancel_requested is not None and self.cancel_requested():
                    raise InterruptedError('OpenAI grasp canceled while awaiting API response')
                time.sleep(0.02)
            return future.result()

    def _record(self, event: dict[str, Any]) -> None:
        if self.event_recorder is not None:
            self.event_recorder(event)

    def _dispatch_tool(self, name: str, arguments: dict[str, Any]) -> dict[str, Any]:
        if name == 'look':
            return self.tools.look(
                head_yaw=float(arguments.get('head_yaw', 0.0)),
                head_pitch=float(arguments.get('head_pitch', 0.0)),
            )
        if name == 'grasp':
            return self.tools.grasp(
                u=float(arguments['u']),
                v=float(arguments['v']),
                bbox=arguments.get('bbox'),
                x_offset_m=float(arguments.get('x_offset_m', 0.0)),
                y_offset_m=float(arguments.get('y_offset_m', 0.0)),
                z_offset_m=float(arguments.get('z_offset_m', 0.0)),
            )
        if name == 'gripper':
            return self.tools.gripper(
                action=str(arguments['action']),
                position=arguments.get('position'),
                lift_after_close=bool(arguments.get('lift_after_close', True)),
            )
        return {'success': False, 'error': f'unknown tool: {name}'}

    def run(self, target: str) -> dict[str, Any]:
        started_at = time.monotonic()
        description = TARGET_DESCRIPTIONS_EN.get(target, target)
        messages: list[dict[str, Any]] = [
            {'role': 'system', 'content': SYSTEM_PROMPT},
            {
                'role': 'user',
                'content': (
                    f'Pick up the target object "{target}" ({description}) from the table in front '
                    'of you. Start by calling look().'
                ),
            },
        ]
        trace: list[dict[str, Any]] = []
        usage_totals = {'prompt_tokens': 0, 'completion_tokens': 0, 'total_tokens': 0}

        for turn in range(1, self.max_turns + 1):
            elapsed = time.monotonic() - started_at
            if elapsed > self.max_wall_sec:
                raise RuntimeError(
                    f'OpenAI grasp exceeded wall-time budget ({elapsed:.1f}s > {self.max_wall_sec}s)'
                )

            t0 = time.monotonic()
            response = self._complete_nonblocking(messages, TOOL_SCHEMAS)
            api_latency = round(time.monotonic() - t0, 3)

            usage = response.get('usage') or {}
            for key in usage_totals:
                usage_totals[key] += int(usage.get(key, 0) or 0)

            choice = response['choices'][0]
            assistant_msg = choice['message']
            messages.append(assistant_msg)
            tool_calls = assistant_msg.get('tool_calls') or []

            if not tool_calls:
                text = (assistant_msg.get('content') or '').strip()
                self._record({'turn': turn, 'latency_s': api_latency, 'assistant_text': text})
                if self.tools.holding_confirmed:
                    return {
                        'success': True,
                        'backend': 'openai',
                        'model': self.client.config.model,
                        'turns': turn,
                        'elapsed_sec': round(time.monotonic() - started_at, 3),
                        'usage': usage_totals,
                        'summary': text,
                        'trace': trace,
                    }
                # Prompt the model once to continue if it stopped before confirming hold
                messages.append(
                    {
                        'role': 'user',
                        'content': (
                            'Physical hold is not confirmed yet. Call look(), grasp(), or '
                            'gripper(action="close") to complete the pick.'
                        ),
                    }
                )
                continue

            pending_images: list[tuple[str, str]] = []
            for call in tool_calls:
                call_id = call['id']
                fn_name = call['function']['name']
                raw_args = call['function'].get('arguments') or '{}'
                try:
                    parsed_args = json.loads(raw_args) if isinstance(raw_args, str) else dict(raw_args)
                except ValueError as error:
                    parsed_args = {}
                    result = {'success': False, 'error': f'invalid JSON arguments: {error}'}
                else:
                    result = self._dispatch_tool(fn_name, parsed_args)

                image_b64 = result.pop('image_base64', None)
                trace_entry = {
                    'turn': turn,
                    'api_latency_s': api_latency,
                    'tool': fn_name,
                    'args': parsed_args,
                    'result': result,
                }
                trace.append(trace_entry)
                self._record(trace_entry)
                print(
                    f'LLM_TOOL turn={turn} tool={fn_name} args={json.dumps(parsed_args, ensure_ascii=False)} '
                    f'ok={result.get("success")} msg={result.get("error") or result.get("message") or ""}',
                    flush=True,
                )

                messages.append(
                    {
                        'role': 'tool',
                        'tool_call_id': call_id,
                        'content': json.dumps(result, ensure_ascii=False),
                    }
                )
                if image_b64:
                    pending_images.append((fn_name, image_b64))

            # OpenAI Chat Completions carries images inside user messages; attach fresh look() frame
            if pending_images:
                content_parts: list[dict[str, Any]] = [
                    {
                        'type': 'text',
                        'text': (
                            f'Latest head camera image for target "{target}" ({description}). '
                            'Read the yellow/green pixel coordinate grid carefully and choose the '
                            'exact center (u, v) and tight bbox [x0, y0, x1, y1] of the target.'
                        ),
                    }
                ]
                for _name, b64 in pending_images:
                    content_parts.append(
                        {
                            'type': 'image_url',
                            'image_url': {
                                'url': f'data:image/jpeg;base64,{b64}',
                                'detail': 'high',
                            },
                        }
                    )
                messages.append({'role': 'user', 'content': content_parts})

            if self.tools.holding_confirmed:
                return {
                    'success': True,
                    'backend': 'openai',
                    'model': self.client.config.model,
                    'turns': turn,
                    'elapsed_sec': round(time.monotonic() - started_at, 3),
                    'usage': usage_totals,
                    'summary': 'physical hold and carry posture confirmed',
                    'trace': trace,
                }

        raise RuntimeError(
            f'OpenAI grasp did not establish physical hold within {self.max_turns} turns'
        )
