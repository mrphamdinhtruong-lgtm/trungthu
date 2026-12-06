# -*- coding: utf-8 -*-
"""flash_arduino.upload: lỗi thoáng qua -> thử lại 1 lần; vẫn lỗi -> hướng dẫn tiếng Việt (nguồn, cáp, cổng bận)."""
import types

import flash_arduino as fa


def _fake_run(codes, calls):
    def run(cmd, check=True, capture=False):
        calls.append(cmd)
        return types.SimpleNamespace(returncode=codes[len(calls) - 1], stdout="")
    return run


def test_retry_then_success(monkeypatch, capsys):
    calls = []
    monkeypatch.setattr(fa, "run", _fake_run([1, 0], calls))
    monkeypatch.setattr(fa.time, "sleep", lambda s: None)
    assert fa.upload("arduino-cli", "/dev/ttyACM0") is True
    assert len(calls) == 2 and calls[0][:4] == ["arduino-cli", "upload", "-p", "/dev/ttyACM0"]
    assert "NẠP THẤT BẠI" not in capsys.readouterr().out


def test_fail_twice_prints_help(monkeypatch, capsys):
    calls = []
    monkeypatch.setattr(fa, "run", _fake_run([1, 1], calls))
    monkeypatch.setattr(fa.time, "sleep", lambda s: None)
    assert fa.upload("arduino-cli", "/dev/ttyACM0") is False
    out = capsys.readouterr().out
    assert len(calls) == 2
    for text in ("NẠP THẤT BẠI", "NGUỒN Pi YẾU", "CÁP USB", "mục 5", "mục 9"):
        assert text in out
