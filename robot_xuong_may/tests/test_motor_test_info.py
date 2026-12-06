# -*- coding: utf-8 -*-
"""ROBOT MENU mục 5 (= tools/motor_test.py params): in firmware, mã cấu hình, MPU-6050 – không quay bánh."""
import os
import sys

import pytest

from conftest import ROOT, run_script
from robot import config as cfg
from robot import fwconfig

pytestmark = pytest.mark.skipif(os.name == "nt", reason="Arduino giả dùng cổng serial ảo (Linux / Pi)")


@pytest.mark.parametrize("imu,good_hash,expect", [
    (True, True, ["KHỚP", "CÓ (WHO_AM_I = 0x68)", "Arduino SẴN SÀNG"]),
    (False, False, ["KHÁC – nạp lại", "KHÔNG THẤY", "Cần xử lý"]),
])
def test_params_describes_arduino(imu, good_hash, expect):
    from robot.fake_arduino import FakeArduino
    fa = FakeArduino(cfg, fwconfig.config_hash(cfg) if good_hash else "deadbeef", imu=imu).start()
    try:
        r = run_script([ROOT / "tools" / "motor_test.py", "--port", fa.port, "params"], timeout=60)
    finally:
        fa.stop()
    assert r.returncode == 0, r.stderr[-500:]
    for text in expect:
        assert text in r.stdout, r.stdout
    assert "gie" in r.stdout and "mode" in r.stdout
    assert not any(line.startswith("W,") for line in fa.rx_lines)       # không gửi lệnh quay bánh
