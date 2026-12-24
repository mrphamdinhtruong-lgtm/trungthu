# -*- coding: utf-8 -*-
"""Hiệu chỉnh riêng của robot (hieu_chinh.json): chiều cao chữ số -> khoảng cách camera đúng mét,
hệ số quãng đường -> dừng đúng trạm khi trụ đã khuất camera (chở tải nặng bánh mecanum trượt/lún)."""
import importlib.util
import json
import os
import sys

import pytest

from conftest import ROOT, make_cfg
from robot import calib
from robot.common import Detection, focal_norm
from test_lane_mode import check_arrivals, lane_cfg, run_lane


def test_save_merges_and_apply_sets_cfg(tmp_path):
    f = tmp_path / "hc.json"
    cfg = make_cfg()
    calib.save(f, {"marker_h_m": calib.marker_updates(cfg, 0.04)})
    calib.save(f, {"odom_scale": 0.93})
    data = json.loads(f.read_text(encoding="utf-8"))
    assert data["odom_scale"] == 0.93 and data["marker_h_m"]["tram_2"] == 0.04
    assert set(data["ngay_do"]) == {"marker_h_m", "odom_scale"}
    notes = calib.apply(cfg, data)
    assert cfg.ODOM_SCALE == 0.93
    assert all(st["marker_h_m"] == 0.04 for st in cfg.STATIONS.values())
    assert any("× 0.930" in n for n in notes)


def test_apply_ignores_absurd_values():
    cfg = make_cfg()
    old = cfg.STATIONS[1]["marker_h_m"]
    calib.apply(cfg, {"odom_scale": 3.0, "marker_h_m": {"tram_1": 2.0}})
    assert cfg.ODOM_SCALE == 1.0 and cfg.STATIONS[1]["marker_h_m"] == old


def test_apply_file_absent_and_env_override(tmp_path, monkeypatch):
    cfg = make_cfg()
    monkeypatch.setenv("ROBOT_CALIB_FILE", str(tmp_path / "khong_co.json"))
    assert calib.apply_file(cfg, tmp_path) == ""
    f = tmp_path / "co.json"
    f.write_text('{"odom_scale": 1.05}', encoding="utf-8")
    monkeypatch.setenv("ROBOT_CALIB_FILE", str(f))
    assert "1.050" in calib.apply_file(cfg, tmp_path) and cfg.ODOM_SCALE == 1.05


def test_math_helpers():
    assert calib.new_marker_h(0.045, [1.2, 1.18, 1.25, 1.2, 0.0], 1.0) == pytest.approx(0.045 / 1.2)
    assert calib.new_marker_h(0.045, [], 1.0) is None
    assert calib.new_odom_scale(1.08, 1.0) == pytest.approx(1 / 1.08)
    assert calib.new_odom_scale(0.01, 1.0) is None


def test_lane_stops_at_station_with_slipping_wheels_once_calibrated():
    """Encoder báo dư 12 % (chở tải): có ODOM_SCALE -> dừng đúng. Chưa hiệu chỉnh cũng chỉ lệch vài cm vì
    vị trí trụ đo bằng chuyển động tính theo CÙNG encoder với quãng đi (sai số thang encoder tự triệt tiêu)."""
    gain = 1.12
    arr_raw, _, _, _, _, st = run_lane(lane_cfg(), odom_gain=gain)
    cfg = lane_cfg(ODOM_SCALE=1.0 / gain)
    arr_cal, _, _, _, _, st2 = run_lane(cfg, odom_gain=gain)
    check_arrivals(arr_cal, st2, cfg, tol_x=0.05)
    err_raw = max(abs(x - (st[s][0] + 0.12)) for s, x, _ in arr_raw)
    err_cal = max(abs(x - (st2[s][0] + 0.12)) for s, x, _ in arr_cal)
    assert err_cal < 0.05 and err_raw < 0.06, (err_raw, err_cal)


def _load_test_model():
    spec = importlib.util.spec_from_file_location("test_model_tool", ROOT / "training" / "test_model.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_test_model_calibration_saves_marker_height(tmp_path, monkeypatch, capsys):
    f = tmp_path / "hc.json"
    monkeypatch.setenv("ROBOT_CALIB_FILE", str(f))
    tm = _load_test_model()
    old = tm.cfg.STATIONS[1]["marker_h_m"]
    fn = focal_norm(tm.cfg.CAMERA_VFOV_DEG)
    h = fn * old / 1.25                       # chiều cao khung -> máy đo 1,25 m trong khi thật 1,00 m
    col = tm.CalibCollector(1.0, 8)
    done = False
    for i in range(8):
        far = Detection("tram_2", 0.6, 0.3, 0.3, 0.32, 0.3 + h / 3)        # trụ xa hơn phía sau – bỏ qua
        near = Detection("tram_1", 0.8, 0.5, 0.4, 0.53, 0.4 + h * (1 + 0.01 * (i % 3)))
        done = col.feed([far, near])
    assert done
    assert col.finish() == 0
    data = json.loads(f.read_text(encoding="utf-8"))
    assert data["marker_h_m"]["tram_1"] == pytest.approx(old / 1.25 * 1.01, rel=0.02)
    assert data["marker_h_m"]["tram_3"] == data["marker_h_m"]["tram_1"]
    assert "ĐÃ LƯU" in capsys.readouterr().out


def test_test_model_calibration_refuses_without_detections(tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOT_CALIB_FILE", str(tmp_path / "hc.json"))
    tm = _load_test_model()
    col = tm.CalibCollector(1.0, 8)
    col.t0 -= 100                              # hết giờ
    assert col.feed([]) is True and col.finish() == 1
    assert not (tmp_path / "hc.json").exists()


@pytest.mark.skipif(os.name == "nt", reason="Arduino giả dùng cổng serial ảo (Linux / Pi)")
def test_motor_test_di_drives_distance_brakes_and_saves_scale(tmp_path):
    import subprocess
    from robot import config as cfg
    from robot import fwconfig
    from robot.fake_arduino import FakeArduino
    f = tmp_path / "hc.json"
    fa = FakeArduino(cfg, fwconfig.config_hash(cfg)).start()
    try:
        r = subprocess.run([sys.executable, str(ROOT / "tools" / "motor_test.py"), "--port", fa.port, "di",
                            "--dai", "0.5", "--speed", "0.15"], input="\n47\n", capture_output=True,
                           encoding="utf-8", errors="replace", cwd=ROOT, timeout=90,
                           env=dict(os.environ, PYTHONIOENCODING="utf-8", ROBOT_CALIB_FILE=str(f)))
    finally:
        fa.stop()
    assert r.returncode == 0, r.stderr[-800:]
    assert "Robot đã dừng" in r.stdout and "ĐÃ LƯU" in r.stdout, r.stdout
    w = [line for line in fa.rx_lines if line.startswith("W,")]
    assert w and "E,1" in fa.rx_lines
    k = json.loads(f.read_text(encoding="utf-8"))["odom_scale"]
    assert 0.85 < k < 0.97, k                 # thước 47 cm / encoder ~50 cm


@pytest.mark.parametrize("text,cm", [("97", 97.0), ("97,5", 97.5), ("0.98", 98.0), ("1m", 100.0), ("", None)])
def test_ask_cm_parses_vietnamese_input(monkeypatch, text, cm):
    spec = importlib.util.spec_from_file_location("motor_test_tool", ROOT / "tools" / "motor_test.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    monkeypatch.setattr("builtins.input", lambda prompt="": text)
    assert mod._ask_cm("? ") == (pytest.approx(cm) if cm is not None else None)
