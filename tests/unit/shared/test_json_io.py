"""Atomic JSON output defaults and explicit UTF-8 text."""

import json

from robot_contracts.io import write_json_atomic


def test_atomic_writer_keeps_ascii_default_and_can_preserve_unicode(tmp_path):
    path = tmp_path / "report.json"
    document = {"stage": "稳定确认"}

    write_json_atomic(path, document)
    escaped = path.read_text(encoding="utf-8")
    assert escaped.isascii()
    assert json.loads(escaped) == document

    write_json_atomic(path, document, ensure_ascii=False)
    readable = path.read_text(encoding="utf-8")
    assert document["stage"] in readable
    assert json.loads(readable) == document
