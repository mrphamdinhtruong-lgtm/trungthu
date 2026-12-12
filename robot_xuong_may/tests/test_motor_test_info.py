# -*- coding: utf-8 -*-
"""ROBOT MENU mục 5 (= tools/motor_test.py params): in firmware, mã cấu hình, cảm biến hướng – không quay bánh.
Cấu hình giao cho người dùng: HEADING_SENSOR = "le_compass_v2" (module UART, chưa hỗ trợ) – không hướng dẫn
đấu kiểu I2C SDA/SCL cho module này."""
import os
import sys

import pytest

from conftest import ROOT, run_script
from robot import config as cfg
from robot import fwconfig

pytestmark = pytest.mark.skipif(os.name == "nt", reason="Arduino giả dùng cổng serial ảo (Linux / Pi)")


@pytest.mark.parametrize("imu,good_hash,expect", [
    (True, True, ["KHỚP", "LE COMPASS V2", "Đọc la bàn   : CÓ", "Arduino SẴN SÀNG"]),
    (False, False, ["KHÁC – nạp lại", "LE COMPASS V2", "KHÔNG ĐỌC ĐƯỢC", "Cần xử lý"]),
])
def test_params_describes_arduino(imu, good_hash, expect):
    assert cfg.HEADING_SENSOR == "le_compass_v2" and cfg.LE_COMPASS_ENABLE   # cấu hình giao: firmware đọc la bàn
    from robot.fake_arduino import FakeArduino
    fa = FakeArduino(cfg, fwconfig.config_hash(cfg) if good_hash else "deadbeef", imu=imu).start()
    try:
        r = run_script([ROOT / "tools" / "motor_test.py", "--port", fa.port, "params"], timeout=60)
    finally:
        fa.stop()
    assert r.returncode == 0, r.stderr[-500:]
    for text in expect:
        assert text in r.stdout, r.stdout
    assert "SDA->A4" not in r.stdout and "WHO_AM_I" not in r.stdout    # LE COMPASS V2 không phải I2C
    assert "gie" in r.stdout and "mode" in r.stdout
    assert not any(line.startswith("W,") for line in fa.rx_lines)       # không gửi lệnh quay bánh


def test_live_counts_all_wheels_without_driving_motors():
    """motor_test live: in số vòng 4 bánh + nguồn Pi định kỳ, KHÔNG gửi lệnh quay bánh."""
    from robot.fake_arduino import FakeArduino
    fa = FakeArduino(cfg, fwconfig.config_hash(cfg)).start()
    try:
        r = run_script([ROOT / "tools" / "motor_test.py", "--port", fa.port, "live", "--seconds", "1.5", "--every", "0.5"],
                       timeout=60)
    finally:
        fa.stop()
    assert r.returncode == 0, r.stderr[-500:]
    assert "nguồn Pi:" in r.stdout and "KẾT QUẢ" in r.stdout
    for w in ("FL", "FR", "RL", "RR"):
        assert f"  {w}: 0.00 vòng -> KHÔNG có xung" in r.stdout, r.stdout
    assert not any(line.startswith(("W,", "O,")) for line in fa.rx_lines)   # không quay động cơ


def test_enc_runs_each_wheel_open_loop_and_brakes():
    """motor_test enc (cấp điện động cơ): chỉ lệnh VÒNG HỞ (không W), từng bánh một, kết thúc phanh E,1."""
    import subprocess
    from robot.fake_arduino import FakeArduino
    fa = FakeArduino(cfg, fwconfig.config_hash(cfg)).start()
    try:
        r = subprocess.run([sys.executable, str(ROOT / "tools" / "motor_test.py"), "--port", fa.port, "enc",
                            "--seconds", "1.2"], input="\n", capture_output=True, encoding="utf-8",
                           errors="replace", cwd=ROOT, timeout=90, env=dict(os.environ, PYTHONIOENCODING="utf-8"))
    finally:
        fa.stop()
    assert r.returncode == 0, r.stderr[-800:]
    for w in ("FL", "FR", "RL", "RR"):                     # Arduino giả: duty 0,3 -> ~33 RPM, bánh khác 0
        assert f"  {w}:  +" in r.stdout and "ĐẠT" in r.stdout, r.stdout
    assert "bánh khác cũng báo" not in r.stdout
    assert not any(line.startswith("W,") for line in fa.rx_lines)          # không chạy vòng kín
    duties = [line for line in fa.rx_lines if line.startswith("O,")]
    assert any(line.startswith("O,0.300,0.000,0.000,0.000") for line in duties)
    assert any(line.startswith("O,0.000,0.000,0.000,0.300") for line in duties)
    assert not any(line.count("0.300") > 1 for line in duties)              # lượt từng bánh: chỉ 1 bánh chạy
    assert any(line.startswith("O,0.500,0.500,0.500,0.500") for line in duties)   # lượt cả 4 bánh
    assert "CẢ 4 BÁNH" in r.stdout and "cả 4 encoder có xung" in r.stdout, r.stdout
    assert "NGUỒN PI TRONG LÚC ĐỘNG CƠ CHẠY" in r.stdout
    assert "E,1" in fa.rx_lines


def test_enc_both_tests_forward_and_reverse_and_names_direction_wires():
    """enc --both: mỗi bánh chạy TIẾN rồi LÙI (duty âm), in kết quả 2 chiều; tra đúng dây chiều theo MOTOR_INVERT."""
    import subprocess
    from robot.fake_arduino import FakeArduino
    import importlib.util
    spec = importlib.util.spec_from_file_location("motor_test_mod", ROOT / "tools" / "motor_test.py")
    mt = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mt)
    inv = cfg.MOTOR_INVERT
    for i in range(4):                                      # tiến (+) và lùi (-) luôn là 2 dây khác nhau của cùng bánh
        fwd, rev = mt._dir_path(i, 1.0), mt._dir_path(i, -1.0)
        assert {fwd, rev} == {mt._IN1_PATH[i], mt._IN2_PATH[i]}
        assert fwd == (mt._IN2_PATH[i] if inv[i] else mt._IN1_PATH[i])
    fa = FakeArduino(cfg, fwconfig.config_hash(cfg)).start()
    try:
        r = subprocess.run([sys.executable, str(ROOT / "tools" / "motor_test.py"), "--port", fa.port, "enc",
                            "--both", "--duty-all", "0", "--seconds", "1.0"], input="\n", capture_output=True,
                           encoding="utf-8", errors="replace", cwd=ROOT, timeout=120,
                           env=dict(os.environ, PYTHONIOENCODING="utf-8"))
    finally:
        fa.stop()
    assert r.returncode == 0, r.stderr[-800:]
    for w in ("FL", "FR", "RL", "RR"):
        assert f"-> Chạy bánh {w} TIẾN" in r.stdout and f"-> Chạy bánh {w} LÙI" in r.stdout, r.stdout
    assert r.stdout.count("|  LÙI") == 4 and "hỏng" not in r.stdout, r.stdout
    duties = [line for line in fa.rx_lines if line.startswith("O,")]
    assert any(line.startswith("O,-0.300,0.000,0.000,0.000") for line in duties)
    assert any(line.startswith("O,0.000,0.000,0.000,-0.300") for line in duties)
    assert not any(line.startswith("O,0.500") for line in duties)          # --duty-all 0: bỏ lượt cả 4 bánh
    assert "E,1" in fa.rx_lines


def test_load_runs_four_moves_closed_loop_and_brakes():
    """motor_test load (trên sàn, có tải): 4 hướng bằng lệnh W vòng kín, in đánh giá lực + nguồn, kết thúc phanh E,1."""
    import subprocess
    from robot.fake_arduino import FakeArduino
    fa = FakeArduino(cfg, fwconfig.config_hash(cfg)).start()
    try:
        r = subprocess.run([sys.executable, str(ROOT / "tools" / "motor_test.py"), "--port", fa.port, "load",
                            "--seconds", "1.5"], input="\n", capture_output=True, encoding="utf-8",
                           errors="replace", cwd=ROOT, timeout=90, env=dict(os.environ, PYTHONIOENCODING="utf-8"))
    finally:
        fa.stop()
    assert r.returncode == 0, r.stderr[-800:]
    for name in ("TIẾN", "LÙI", "SANG TRÁI", "SANG PHẢI"):
        assert f"-> {name}" in r.stdout, r.stdout
    assert "DỪNG SỚM" not in r.stdout and "ĐỦ LỰC" in r.stdout, r.stdout
    assert "NGUỒN PI TRONG LÚC ĐỘNG CƠ CHẠY" in r.stdout
    w = [line for line in fa.rx_lines if line.startswith("W,")]
    assert w and not any(line.startswith("O,") for line in fa.rx_lines)   # vòng kín, không vòng hở
    assert "E,1" in fa.rx_lines


def test_load_flag_separates_crossed_encoder_from_weak_motor():
    import importlib.util
    spec = importlib.util.spec_from_file_location("motor_test_mod", ROOT / "tools" / "motor_test.py")
    mt = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mt)
    assert mt._load_flag(1.03, 0.0) == ""
    assert mt._load_flag(2.56, 100.0) == "MẤT KIỂM SOÁT"     # số liệu thật: encoder RL/RR chéo nhau
    assert mt._load_flag(0.07, 100.0) == "THIẾU LỰC"
    assert mt._load_flag(0.7, 0.0) == "THIẾU LỰC"
