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


class _FakePicam:
    infos = []
    opened = []

    def __init__(self, num=0):
        _FakePicam.opened.append(num)

    @staticmethod
    def global_camera_info():
        return _FakePicam.infos


def _with_picamera2(monkeypatch, infos):
    mod = types.ModuleType("picamera2")
    mod.Picamera2 = _FakePicam
    _FakePicam.infos, _FakePicam.opened = infos, []
    monkeypatch.setitem(sys.modules, "picamera2", mod)


USB = {"Model": "uvcvideo", "Id": "/base/scb/pcie@7d500000/pci@0,0/usb@0,0-1.1:1.0-6212:f725", "Num": 0}
CSI = {"Model": "imx219", "Id": "/base/soc/i2c0mux/i2c@1/imx219@10", "Num": 1}


@pytest.mark.parametrize("infos,expect", [([USB], None), ([], None), ([USB, CSI], 1), ([CSI], 1)])
def test_csi_camera_num_ignores_usb_webcam(monkeypatch, infos, expect):
    _with_picamera2(monkeypatch, infos)
    assert camera._csi_camera_num() == expect


def test_auto_uses_opencv_for_usb_webcam(monkeypatch):
    """libcamera 0.8 thấy cả webcam USB, nhưng qua picamera2 chỉ ~3–6 khung/giây -> auto phải dùng OpenCV."""
    _with_picamera2(monkeypatch, [USB])
    calls = []
    monkeypatch.setattr(camera.Camera, "_open_picamera2", lambda self, num=0: calls.append(("picam", num)))
    monkeypatch.setattr(camera.Camera, "_open_opencv", lambda self, src: calls.append(("opencv", src)))
    camera.Camera("auto", 0)._open()
    assert calls == [("opencv", 0)]


def test_auto_uses_picamera2_for_csi(monkeypatch):
    _with_picamera2(monkeypatch, [USB, CSI])
    calls = []
    monkeypatch.setattr(camera.Camera, "_open_picamera2", lambda self, num=0: calls.append(("picam", num)))
    monkeypatch.setattr(camera.Camera, "_open_opencv", lambda self, src: calls.append(("opencv", src)))
    camera.Camera("auto", 0)._open()
    assert calls == [("picam", 1)]
