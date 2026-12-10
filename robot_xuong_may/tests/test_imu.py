# -*- coding: utf-8 -*-
"""Con quay MPU-6050 nối Arduino (A4/A5): giao thức, đo hành trình, kiểm tra chân, Arduino giả, lệnh thử."""
import math
import os
import time
import types

import pytest

from robot import config, fwconfig
from robot.kinematics import MecanumKinematics
from robot.odometry import Odometry
from robot.serial_link import parse_line

from conftest import ROOT, run_script


def test_parse_telemetry_with_and_without_yaw():
    k, t = parse_line("T,1000,1.0,2.0,3.0,4.0,0.1,0.2,0.3,0.4,8,2,0.00,123.4")
    assert k == "T" and t.yaw == pytest.approx(123.4) and t.yaw_ok
    k, t = parse_line("T,1000,1.0,2.0,3.0,4.0,0.1,0.2,0.3,0.4,0,2,0.00,0.0")
    assert not t.yaw_ok                                   # cờ bit3 = 0: không có MPU-6050
    k, t = parse_line("T,1000,1.0,2.0,3.0,4.0,0.1,0.2,0.3,0.4,8,2,11.90")   # firmware cũ (13 trường)
    assert t.yaw is None and not t.yaw_ok and t.vbat == pytest.approx(11.9)
    k, i = parse_line("I,ROBOT_FW,1.1.0,abcd1234,20,2,104")
    assert i["imu"] == 0x68
    assert parse_line("I,ROBOT_FW,1.0.0,abcd1234,20,2")[1]["imu"] == 0


def test_odometry_prefers_gyro_heading():
    kin = MecanumKinematics.from_config(config)
    odo = Odometry(kin)
    fwd = kin.inverse(0.2, 0.0, 0.0)
    odo.update(fwd, 0.0, 0.0)
    for k in range(1, 11):                                # bánh báo đi thẳng, con quay báo quay trái 90°
        odo.update(fwd, 0.1 * k, 9.0 * k)
    assert math.degrees(odo.th) == pytest.approx(90.0, abs=1e-6)
    assert odo.y > 0.05                                   # quỹ đạo cong sang trái
    th = odo.th
    odo.update(fwd, 1.1, 300.0)                           # nhảy 210° (Arduino reset) -> bỏ qua
    assert abs(odo.th - th) < 0.01
    odo2 = Odometry(kin)                                  # không có con quay -> dùng bánh như cũ
    rot = kin.inverse(0.0, 0.0, 1.0)
    odo2.update(rot, 0.0)
    odo2.update(rot, 0.1)
    assert odo2.th == pytest.approx(0.1, rel=1e-6)


def _cfg(**over):
    """Bản sao robot/config.py với vài giá trị đổi (không sửa file thật)."""
    c = types.SimpleNamespace(**{k: getattr(config, k) for k in dir(config) if k.isupper()})
    for k, v in over.items():
        setattr(c, k, v)
    return c


IMU_CFG = dict(IMU_ENABLE=True, LE_COMPASS_ENABLE=False)      # kiểu cũ: MPU-6050 I2C ở A4/A5


def test_a4_a5_conflict_is_rejected():
    fwconfig.header_body(_cfg())                          # cấu hình giao cho người dùng phải hợp lệ
    for sensor in ({}, IMU_CFG):                          # la bàn LE (giao) hoặc MPU-6050: A4/A5 đã bận
        for pin in ("ESTOP_INPUT_ENABLE", "BATTERY_SENSE_ENABLE"):
            with pytest.raises(ValueError, match="A4"):
                fwconfig.header_body(_cfg(**sensor, **{pin: True}))
    with pytest.raises(ValueError, match="LE_COMPASS_ENABLE"):
        fwconfig.header_body(_cfg(IMU_ENABLE=True, LE_COMPASS_ENABLE=True))   # 2 cảm biến cùng A4/A5
    free = fwconfig.header_body(_cfg(IMU_ENABLE=False, LE_COMPASS_ENABLE=False, ESTOP_INPUT_ENABLE=True))
    assert "#define IMU_ENABLE             0" in free and "#define LE_COMPASS_ENABLE      0" in free


@pytest.mark.skipif(os.name != "posix", reason="Arduino giả cần pty")
@pytest.mark.parametrize("le", [True, False], ids=["la_ban_le", "mpu6050"])
@pytest.mark.parametrize("imu", [True, False])
def test_fake_arduino_reports_yaw(imu, le):
    pytest.importorskip("serial")
    from robot.fake_arduino import FakeArduino
    from robot.serial_link import SerialLink
    c = _cfg() if le else _cfg(**IMU_CFG)
    fa = FakeArduino(c, fwconfig.config_hash(c), imu=imu).start()
    link = SerialLink(fa.port, config.SERIAL_BAUD).open(wait_info_s=3.0)
    try:
        assert link.info["imu"] == (0x68 if imu and not le else 0)    # la bàn LE: WHO_AM_I báo 0
        rpm = MecanumKinematics.from_config(config).inverse(0.0, 0.0, 0.8)   # quay trái tại chỗ
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0:
            link.send_wheels(rpm)
            time.sleep(0.05)
        tel = link.telemetry
        if not imu:
            assert not tel.yaw_ok
            return
        assert tel.yaw_ok and 20.0 < tel.yaw < 60.0       # ~0.8 rad/s × ~1 s (có quán tính)
        if not le:
            link.gyro_zero()                              # MPU-6050 đang quay -> từ chối đo độ lệch 0
            time.sleep(0.2)
            assert ["ERR", "G_MOVING"] in list(link.acks)
        link.stop()
        time.sleep(1.0)
        link.gyro_zero()
        time.sleep(0.3)
        assert ["OK", "G"] in list(link.acks) and link.telemetry.yaw < 1.0
    finally:
        link.close()
        fa.stop()


@pytest.mark.skipif(os.name != "posix", reason="Arduino giả cần pty")
def test_motor_test_imu_command():
    """Cấu hình giao (la bàn LE COMPASS V2): lệnh imu đặt góc 0 rồi đọc góc qua cổng serial thật (pty)."""
    pytest.importorskip("serial")
    from robot.fake_arduino import FakeArduino
    fa = FakeArduino(config, fwconfig.config_hash(config)).start()
    try:
        import subprocess
        import sys
        r = subprocess.run([sys.executable, str(ROOT / "tools" / "motor_test.py"), "--port", fa.port, "imu",
                            "--seconds", "1"], input="\n", capture_output=True, encoding="utf-8",
                           env=dict(os.environ, PYTHONIOENCODING="cp1252"), timeout=60)
        assert r.returncode == 0, r.stderr[-800:]
        assert "La bàn LE COMPASS V2" in r.stdout and "WHO_AM_I" not in r.stdout
        assert "OK,G" in r.stdout                         # đặt góc = 0 thành công
        assert "chưa xoay đủ" in r.stdout                 # không ai xoay robot giả -> không kết luận
    finally:
        fa.stop()


class _Link:
    """Arduino giả tối thiểu cho cmd_imu: G -> OK, góc = yaw sau khi 'xoay'."""
    def __init__(self, who, yaw):
        self.info, self.acks, self._yaw = {"imu": who}, [], yaw
        self.telemetry = types.SimpleNamespace(yaw=0.0, yaw_ok=True)

    def gyro_zero(self):
        self.acks.append(["OK", "G"])
        self.telemetry = types.SimpleNamespace(yaw=self._yaw, yaw_ok=True)


def _motor_test():
    import importlib.util
    spec = importlib.util.spec_from_file_location("motor_test_imu", ROOT / "tools" / "motor_test.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.parametrize("le,who,yaw,expect", [
    (False, 0x68, 88.0, ["WHO_AM_I = 0x68", "ĐÚNG CHIỀU", "Giữ IMU_YAW_SIGN"]),
    (False, 0x68, 272.0, ["NGƯỢC DẤU", "IMU_YAW_SIGN = -"]),
    (True, 0, 72.0, ["La bàn LE COMPASS V2", "ĐÚNG CHIỀU", "LE_COMPASS_DEG_PER_UNIT = 0.1250"]),
    (True, 0, 290.0, ["NGƯỢC DẤU", "LE_COMPASS_YAW_SIGN = -1"]),
])
def test_cmd_imu_sign_and_scale(monkeypatch, capsys, le, who, yaw, expect):
    mt = _motor_test()
    monkeypatch.setattr(mt.cfg, "HEADING_SENSOR", "le_compass_v2" if le else "mpu6050_i2c")
    monkeypatch.setattr(mt.cfg, "IMU_ENABLE", not le)
    monkeypatch.setattr(mt.cfg, "LE_COMPASS_ENABLE", le)
    monkeypatch.setattr(mt.cfg, "LE_COMPASS_DEG_PER_UNIT", 0.1)
    monkeypatch.setattr(mt.cfg, "LE_COMPASS_YAW_SIGN", 1)
    monkeypatch.setattr(mt.cfg, "IMU_YAW_SIGN", 1, raising=False)
    monkeypatch.setattr("builtins.input", lambda *a: "")
    mt.cmd_imu(_Link(who, yaw), types.SimpleNamespace(seconds=0.3))
    out = capsys.readouterr().out
    for s in expect:
        assert s in out, out


def test_drive_open_loop_fallback_sends_duty(monkeypatch):
    """DRIVE_OPEN_LOOP = True (encoder hỏng): send_wheels gửi 'O,duty' thay cho 'W,rpm'; mặc định vẫn là 'W'."""
    pytest.importorskip("serial")
    from robot.fake_arduino import FakeArduino
    from robot.serial_link import SerialLink
    assert config.DRIVE_OPEN_LOOP is False                       # cấu hình giao: vòng kín
    fa = FakeArduino(config, fwconfig.config_hash(config)).start()
    link = SerialLink(fa.port, config.SERIAL_BAUD).open(wait_info_s=3.0)
    try:
        link.send_wheels([47.5, -95.0, 0.0, 190.0])
        monkeypatch.setattr(config, "DRIVE_OPEN_LOOP", True)
        monkeypatch.setattr(config, "OPEN_LOOP_FULL_RPM", 95.0)
        link.send_wheels([47.5, -95.0, 0.0, 190.0])
        time.sleep(0.3)
    finally:
        link.stop()
        link.close()
        fa.stop()
    assert "W,47.5,-95.0,0.0,190.0" in fa.rx_lines
    assert "O,0.500,-1.000,0.000,1.000" in fa.rx_lines
