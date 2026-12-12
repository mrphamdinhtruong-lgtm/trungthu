# -*- coding: utf-8 -*-
"""Arduino không trả lời lệnh '?' -> ROBOT MENU mục 5 phải nói RÕ nguyên nhân (im lặng / rác / chương trình khác)."""
import os
import threading
import time

import pytest

from conftest import ROOT, run_script
from robot.serial_link import SerialLink

pytestmark = pytest.mark.skipif(os.name == "nt", reason="cổng serial ảo (pty) chỉ có trên Linux / Pi")


class _Board:
    """Cổng serial ảo: im lặng (text=None) hoặc lặp lại 1 dòng chữ (giả chương trình khác trên Arduino)."""

    def __init__(self, text=None):
        import tty
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.port = os.ttyname(self.slave)
        self.text = text
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self._stop.is_set():
            if self.text is not None:
                try:
                    os.write(self.master, self.text)
                except OSError:
                    return
            time.sleep(0.2)

    def __enter__(self):
        self._t.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._t.join(timeout=1.0)
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass


def test_hint_texts_without_serial():
    link = SerialLink("COM9")
    assert "IM LẶNG HOÀN TOÀN" in link.no_reply_hint() and "tháo dây VCC" in link.no_reply_hint()
    link.rx_bytes = 37
    assert "37 byte" in link.no_reply_hint() and "mục 8" in link.no_reply_hint()
    link.raw_tail.append("Hello World")
    assert "Hello World" in link.no_reply_hint() and "không phải firmware robot" in link.no_reply_hint()


@pytest.mark.parametrize("text,expect", [
    (None, "IM LẶNG HOÀN TOÀN"),
    (b"Hello from blink sketch\n", "Hello from blink sketch"),
])
def test_menu5_explains_no_reply(text, expect):
    with _Board(text) as board:
        r = run_script([ROOT / "tools" / "motor_test.py", "--port", board.port, "params"], timeout=60)
    out = r.stdout + r.stderr
    assert r.returncode != 0
    assert f"Arduino không trả lời ở cổng {board.port}" in out, out
    assert expect in out, out


def test_open_resets_board_once_then_reads_info(monkeypatch):
    """Lần hỏi đầu không thấy trả lời -> tự reset (DTR) rồi hỏi lại; bản tin I đến sau reset vẫn nhận."""
    link = SerialLink("COM9")
    calls = []

    class _Ser:
        dtr = True

        def __setattr__(self, k, v):
            calls.append((k, v))
            if k == "dtr" and v is True and len(calls) >= 2:
                link._handle("I,ROBOT_FW,1.1.0,b4960a64,20,2,104")
            object.__setattr__(self, k, v)

    link.ser = _Ser()
    monkeypatch.setattr(time, "sleep", lambda s: None)
    monkeypatch.setattr(link, "_write", lambda text: None)
    link._ask_info(0.01)
    assert link.info is None
    assert link._reset_board() is True
    link._ask_info(0.01)
    assert calls == [("dtr", False), ("dtr", True)]
    assert link.info is not None and link.info.get("imu") == 104
