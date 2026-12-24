# -*- coding: utf-8 -*-
"""Màn hình: khoanh vùng trạm nhận ra (khung + nhãn) và tự tìm màn hình của Pi khi gõ lệnh từ remote shell."""
import numpy as np
import pytest

from conftest import make_cfg
from robot import display as dsp
from robot.common import Detection, focal_norm

cv2 = pytest.importorskip("cv2")


def test_find_display_keeps_existing_env():
    env = {"DISPLAY": ":1"}
    assert dsp.find_display(env) == ":1" and env == {"DISPLAY": ":1"}


def test_find_display_points_remote_shell_to_pi_desktop(tmp_path):
    rt = tmp_path / "run"
    rt.mkdir()
    (rt / "wayland-0").touch()
    (rt / "wayland-0.lock").touch()
    x11 = tmp_path / "x11"
    x11.mkdir()
    (x11 / "X0").touch()
    env = {"XDG_RUNTIME_DIR": str(rt)}
    got = dsp.find_display(env, x11_dir=str(x11))
    assert env["WAYLAND_DISPLAY"] == "wayland-0" and env["DISPLAY"] == ":0"
    assert "wayland-0" in got and ":0" in got


def test_find_display_none_without_desktop(tmp_path):
    env = {"XDG_RUNTIME_DIR": str(tmp_path)}
    assert dsp.find_display(env, x11_dir=str(tmp_path / "khong_co")) == ""
    assert "DISPLAY" not in env and "WAYLAND_DISPLAY" not in env


def test_draw_boxes_outlines_each_station_with_its_color():
    cfg = make_cfg()
    img = np.zeros((360, 640, 3), np.uint8)
    dets = [Detection("tram_1", 0.82, 0.70, 0.60, 0.80, 0.95),
            Detection("tram_2", 0.64, 0.50, 0.45, 0.53, 0.52),
            Detection("tram_3", 0.64, 0.51, 0.46, 0.54, 0.53)]      # 2 trụ xa sát nhau
    n = dsp.draw_boxes(img, dets, cfg, focal_norm(cfg.CAMERA_VFOV_DEG), target_cls="tram_1")
    assert n == 3
    x1, y2 = int(0.70 * 640), int(0.95 * 360) - 1
    assert tuple(img[y2, x1 + 20]) == dsp.STATION_COLORS[0]          # cạnh dưới khung trạm 1 màu lá
    assert img[int(0.75 * 360), int(0.75 * 640)].sum() == 0          # giữa khung để trống (thấy được vật)
    assert (img == np.array(dsp.STATION_COLORS[1], np.uint8)).all(axis=2).sum() > 50
    assert (img == np.array(dsp.STATION_COLORS[2], np.uint8)).all(axis=2).sum() > 50


def test_display_falls_back_to_console_without_screen(monkeypatch):
    monkeypatch.setattr(dsp, "find_display", lambda: "")
    d = dsp.Display(make_cfg(), gui=True)
    assert d.gui is False


def test_test_model_draw_shows_status_bar():
    import importlib.util
    from conftest import ROOT
    spec = importlib.util.spec_from_file_location("tm_draw", ROOT / "training" / "test_model.py")
    tm = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tm)
    blank = np.full((360, 640, 3), 90, np.uint8)
    out = tm.draw(blank.copy(), [], 4.2, 236)
    assert out[5, 5].sum() == 0                                      # thanh trạng thái đen trên cùng
    out2 = tm.draw(blank.copy(), [Detection("tram_2", 0.7, 0.4, 0.4, 0.5, 0.7)], 4.2, 236)
    assert (out2 != out).any()
