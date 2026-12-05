# -*- coding: utf-8 -*-
"""Dò webcam không in cảnh báo OpenCV – cả bản pip (cv2.utils.logging) lẫn bản apt của Raspberry Pi OS (cv2.setLogLevel)."""
import sys
import types

import pytest

from robot import camera


def _fake_cv2(kind):
    calls = []
    cv2 = types.ModuleType("cv2")
    cv2.CAP_V4L2, cv2.CAP_DSHOW, cv2.CAP_MSMF = 200, 700, 1400
    level = {"v": 3}

    def set_level(v):
        calls.append(v)
        old, level["v"] = level["v"], v
        return old

    if kind == "pip":
        lg = types.SimpleNamespace(LOG_LEVEL_SILENT=0, getLogLevel=lambda: level["v"], setLogLevel=set_level)
        cv2.utils = types.SimpleNamespace(logging=lg)
    else:                                   # apt (Debian / Raspberry Pi OS): không có cv2.utils.logging
        cv2.utils = types.SimpleNamespace()
        cv2.setLogLevel = set_level
    return cv2, calls, level


@pytest.mark.parametrize("kind", ["pip", "apt"])
def test_quiet_silences_and_restores(monkeypatch, kind):
    cv2, calls, level = _fake_cv2(kind)
    monkeypatch.setitem(sys.modules, "cv2", cv2)
    with camera._QuietCV():
        assert level["v"] == 0              # im lặng trong lúc dò
    assert level["v"] == 3 and calls == [0, 3]


def test_quiet_without_any_logging_api(monkeypatch):
    monkeypatch.setitem(sys.modules, "cv2", types.ModuleType("cv2"))
    with camera._QuietCV():
        pass


def test_linux_uses_only_v4l2(monkeypatch):
    cv2, _, _ = _fake_cv2("apt")
    monkeypatch.setitem(sys.modules, "cv2", cv2)
    monkeypatch.setattr(sys, "platform", "linux")
    assert camera._webcam_apis() == [200]   # không thử GStreamer / Orbbec (chậm + in cảnh báo)
    monkeypatch.setattr(sys, "platform", "win32")
    assert camera._webcam_apis() == [700, 1400, None]


def test_list_skips_missing_dev_video(monkeypatch):
    monkeypatch.setattr(sys, "platform", "linux")
    opened = []
    monkeypatch.setattr(camera, "open_webcam", lambda i: opened.append(i))
    monkeypatch.setattr(camera.Path, "exists", lambda self: str(self) == "/dev/video0")
    assert camera.list_webcams(5) == []
    assert opened == [0]                     # chỉ thử thiết bị có thật
