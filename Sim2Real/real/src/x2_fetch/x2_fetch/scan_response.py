"""Catalog reply parsing and nonfatal diagnostic persistence."""
import json
from pathlib import Path
import re
from x2_grasp.grounding import parse_labeled_bboxes, safe_artifact_component


def completion_text(content):
    if isinstance(content, str):
        return content
    if isinstance(content, list):
        parts = (item.get('text', '') if isinstance(item, dict) else getattr(item, 'text', '')
                 for item in content)
        return ''.join(part for part in parts if isinstance(part, str))
    return ''


def parse_scan_response(text):
    parsed = parse_labeled_bboxes(text)
    if parsed:
        return parsed  # Ignore explanatory prose and Markdown surrounding valid rows.
    stripped = text.strip()
    fenced = re.fullmatch(r'(```|~~~)[^\r\n]*\r?\n(.*?)\r?\n\1', stripped, re.DOTALL)
    if fenced:
        stripped = fenced.group(2).strip()
    if stripped.upper() == 'NONE':
        return []
    if not stripped:
        raise RuntimeError('识别回复为空，未获得目标框')
    raise RuntimeError('识别回复无法解析，未获得有效的带类别目标框')


def persist_scan_response(record, logger, root=None):
    """Log only selected metadata/completion text, never the API request or headers."""
    try:
        root = Path(root) if root is not None else Path.home()/'.local/state/x2-grasp/vision-responses'
        root.mkdir(parents=True, exist_ok=True)
        path = root/(safe_artifact_component(record['scan_id'])+'.json')
        path.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding='utf-8')
        logger.info(f'识别回复已保存：{path}')
        return path
    except Exception as exc:
        try:
            logger.warning(f'识别诊断日志写入失败：{exc}')
        except Exception:
            pass
        return None  # Diagnostic failure cannot reject a usable detection.
