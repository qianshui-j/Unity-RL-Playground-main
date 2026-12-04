"""Reply layout must not decide whether a valid target reaches grasping."""
import json
from types import SimpleNamespace

import pytest

from x2_fetch.scan_response import completion_text, parse_scan_response, persist_scan_response


BOX = 'name=bottle <bbox>400 300 600 700</bbox>'


@pytest.mark.parametrize('reply', [
    BOX, '检测到水瓶：\n'+BOX+'\n识别完成。', '- '+BOX,
    '```text\n'+BOX+'\n```', '~~~\n'+BOX+'\n~~~',
    'NAME=BOTTLE\n<BBOX>400, 300,\n600, 700</BBOX>', 'NONE\n'+BOX,
])
def test_valid_box_survives_layout(reply):
    assert parse_scan_response(reply) == parse_scan_response(BOX)


def test_all_candidates_preserved_on_same_line():
    parsed = parse_scan_response(BOX+' name=bottle <bbox>100 100 200 200</bbox>')
    assert len(parsed) == 2
    assert parsed[0][1] != parsed[1][1]


@pytest.mark.parametrize('reply', ['NONE', ' none\n', '```text\nNONE\n```', '~~~\nNONE\n~~~'])
def test_explicit_absence(reply):
    assert parse_scan_response(reply) == []


@pytest.mark.parametrize('reply,error', [
    ('', '为空'), ('\n ', '为空'), ('```text\n\n```', '为空'),
    ('unparseable', '无法解析'), ('There is NONE.', '无法解析'),
    ('name=bottle <bbox>-1 0 600 700</bbox>', '无法解析'),
    ('name=bottle <bbox>400 300 1001 700</bbox>', '无法解析'),
    ('name=bottle <bbox>600 300 400 700</bbox>', '无法解析'),
])
def test_invalid_reply_is_not_no_target(reply, error):
    with pytest.raises(RuntimeError, match=error):
        parse_scan_response(reply)


@pytest.mark.parametrize('content,expected', [
    (BOX, BOX), (None, ''), ([], ''),
    ([{'text':'name=bottle '}, {'text':'<bbox>400 300 600 700</bbox>'}], BOX),
    ([None, {'text':None}, {'type':'image_url'}, SimpleNamespace(text=BOX)], BOX),
])
def test_completion_text(content, expected):
    assert completion_text(content) == expected


def test_diagnostics_save_completion_and_context(tmp_path):
    messages = []
    logger = SimpleNamespace(info=messages.append, warning=messages.append)
    record = dict(scan_id='../test', request_id='arrival', selection_id='bottle-id',
                  stage='final_target_lock', response_id='response', finish_reason='stop',
                  text=BOX, raw_content=BOX, image_stamp_ns=123, parsed_count=1, error='')
    path = persist_scan_response(record, logger, tmp_path)
    assert path.parent == tmp_path
    assert json.loads(path.read_text()) == record
    assert messages and '识别回复已保存' in messages[0]


def test_unwritable_diagnostics_do_not_abort(tmp_path):
    root = tmp_path/'file'
    root.write_text('not a directory')
    messages = []
    logger = SimpleNamespace(info=messages.append, warning=messages.append)
    assert persist_scan_response({'scan_id':'test'}, logger, root) is None
    assert '识别诊断日志写入失败' in messages[0]
    def broken_logger(message):
        raise RuntimeError('logger closed')
    logger.warning = broken_logger
    assert persist_scan_response({'scan_id':'test'}, logger, root) is None
