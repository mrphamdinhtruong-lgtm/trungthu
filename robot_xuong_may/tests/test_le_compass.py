# -*- coding: utf-8 -*-
"""
La bàn LE COMPASS V2 (module UART: GND, +5V, TX, RX – KHÔNG phải I2C), giao thức CHƯA có tài liệu:
  * robot/uart_probe.py: đo baud / khung từ thời điểm cạnh xung – không đoán giao thức, không tạo góc
  * tools/le_compass_probe.py với Arduino giả chạy bản chẩn đoán (cổng serial ảo)
  * ROBOT MENU mục 5 (motor_test params) phân biệt MPU6050 I2C / LE COMPASS V2 / bản chẩn đoán
  * flash_arduino.py --sniffer, main.py không dùng góc khi chưa đọc được la bàn
"""
import importlib.util
import os
import random
import re
import select
import threading
import types

import pytest

from conftest import ROOT, run_script
from robot import config as cfg
from robot import fwconfig
from robot.uart_probe import (Capture, a4_verdict, analyze, dump_lines, estimate_baud, parse_dump,
                              synth_capture)

posix_only = pytest.mark.skipif(os.name == "nt", reason="cổng serial ảo (pty) chỉ có trên Linux / Pi")


def _msgs(n=30, length=10, seed=3):
    """Dữ liệu thử ngẫu nhiên (KHÔNG phải giao thức la bàn) – đủ đa dạng để phân biệt kiểu khung."""
    rnd = random.Random(seed)
    head = [rnd.randrange(256) for _ in range(2)]
    return [head + [i & 0xFF] + [rnd.randrange(256) for _ in range(length - 3)] for i in range(n)]


def _bytes(info):
    return [[v for _, v in m] for m in info.get("messages", [])]


# ---------------------------------------------------------------------
# Bộ phân tích (không cần phần cứng)
# ---------------------------------------------------------------------
@pytest.mark.parametrize("baud,fmt", [(9600, (8, "N", 1)), (19200, (8, "E", 1)), (38400, (8, "O", 1)),
                                      (115200, (8, "N", 1)), (1200, (8, "N", 1))])
def test_detects_baud_and_frame(baud, fmt):
    msgs = _msgs(n=6 if baud == 1200 else 30)
    period = 30 if baud > 4800 else 150                              # chu kỳ > thời gian 1 bản tin 10 byte
    cap = synth_capture(msgs, baud, period, fmt=fmt, jitter_us=0.4)
    info, rep = analyze(cap)
    name = "%d%s%d" % fmt
    assert info["baud"].nearest == baud and abs(info["baud"].dev_pct) < 1.0
    assert info["consistent"] == [name], rep
    got = _bytes(info)
    assert got and all(m in msgs for m in got)                       # giải mã đúng từng byte
    assert info["period_ms"] == pytest.approx(period, abs=0.5)
    text = "\n".join(rep)
    assert "°" not in text and "góc =" not in text                    # không bao giờ tự tính góc
    assert "ý nghĩa phải theo tài liệu" in text


@pytest.mark.parametrize("fmt,same", [((8, "N", 2), {"8N1", "8N2"}), ((7, "E", 1), {"8N1", "7E1"})])
def test_same_bit_count_frames_are_reported_ambiguous(fmt, same):
    """8N2 / 7E1 có cùng số bit với 8N1 -> đo tín hiệu KHÔNG chốt được, phải báo cần tài liệu (không chọn bừa)."""
    msgs = [[v & (0x7F if fmt[0] == 7 else 0xFF) for v in m] for m in _msgs()]
    info, rep = analyze(synth_capture(msgs, 57600, 20, fmt=fmt))
    assert set(info["consistent"]) == same
    assert any("KHÔNG phân biệt được" in s and "cần tài liệu" in s for s in rep)


def test_no_signal_asks_for_documentation():
    info, rep = analyze(Capture(1, [], 3e6))
    assert info["signal"] is False
    text = "\n".join(rep)
    assert "KHÔNG CÓ TÍN HIỆU" in text and "CẦN TÀI LIỆU" in text and "không tự gửi lệnh" in text


def test_dump_roundtrip_long_gap_and_memory_limit():
    cap = synth_capture(_msgs(40), 9600, 20)
    cap.deltas_us.insert(5, 5_000_000.0)                             # khoảng nghỉ 5 s (mã hóa 2 giá trị)
    big = parse_dump(dump_lines(cap, max_slots=100000))
    assert big.deltas_us == cap.deltas_us and big.elapsed_us == cap.elapsed_us and not big.full
    small = parse_dump(dump_lines(cap))                              # bản chẩn đoán chỉ giữ 450 giá trị
    assert small.full and len(small.deltas_us) < len(cap.deltas_us)
    assert small.elapsed_us == pytest.approx(sum(small.deltas_us))
    with pytest.raises(ValueError, match="thiếu dữ liệu"):
        parse_dump(dump_lines(cap)[:-3] + ["Z"])


def test_capture_starting_mid_stream_still_decodes():
    """Bắt đầu ghi GIỮA 1 luồng byte liên tục (không có khoảng nghỉ) -> vẫn tìm được ranh giới byte."""
    rnd = random.Random(7)
    stream = [[rnd.randrange(256) for _ in range(300)]]
    cap = synth_capture(stream, 115200, 1000, lead_ms=0.0)
    lvl, k = 1, 7                                                    # bỏ 7 cạnh đầu: rơi vào giữa 1 byte
    for _ in range(k):
        lvl ^= 1
    cut = Capture(lvl, [sum(cap.deltas_us[:k + 1]) - sum(cap.deltas_us[:k])] + cap.deltas_us[k + 1:400],
                  sum(cap.deltas_us[:400]) + 50, full=True)
    cut.deltas_us[0] = 3.0
    info, rep = analyze(cut)
    assert info["consistent"] and info["consistent"][0] == "8N1", rep
    data = [v for m in _bytes(info) for v in m]
    s = bytes(stream[0])
    assert len(data) > 20 and bytes(data[2:20]) in s


def test_dropped_edges_and_inverted_line_are_flagged():
    cap = synth_capture(_msgs(), 9600, 20)
    cap.dropped = 2
    _, rep = analyze(cap)
    assert any("BỎ 2 cặp cạnh" in s for s in rep) and any("8N1" in s for s in rep)
    cap.dropped = 200
    _, rep = analyze(cap)
    assert any("QUÁ NHANH" in s for s in rep)
    inv = synth_capture(_msgs(), 9600, 20)
    inv.level0 = 0                                                   # cùng thời điểm cạnh, mức đảo ngược
    info, rep = analyze(inv)
    assert info["idle"] == 0 and any("RS-232" in s for s in rep)


def test_too_fast_or_noise_is_not_guessed():
    noise = Capture(1, [random.Random(1).uniform(2, 40) for _ in range(300)], 20000)
    info, rep = analyze(noise)
    assert not info["baud"].ok and "consistent" not in info
    assert estimate_baud(Capture(1, [3.0] * 100, 400)).ok is False   # xung 3 µs: vượt khả năng đo


def test_a4_verdict_thresholds():
    assert any("KHÔNG DÙNG ĐƯỢC" in s for s in a4_verdict(9600, 200, 10))          # SoftwareSerial
    assert any("ĐÁP ỨNG theo mô phỏng" in s for s in a4_verdict(19200, 200, 10))
    assert any("BIÊN" in s for s in a4_verdict(38400, 200, 10))
    assert any("SC16IS750" in s and "Mega 2560" in s for s in a4_verdict(115200, 2000, 10))


# ---------------------------------------------------------------------
# Arduino giả chạy BẢN CHẨN ĐOÁN (cổng serial ảo)
# ---------------------------------------------------------------------
class FakeSniffer:
    def __init__(self, cap=None, ident="I,LE_SNIFFER,1.0,00000000,0,0,0", reply=None):
        import tty
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.port = os.ttyname(self.slave)
        self.cap, self.ident, self.rx, self.reply = cap, ident, [], reply
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, daemon=True)

    def _reply(self, line):
        if line == "?":
            out = [self.ident]
        elif line == "L":
            out = [f"L,{len(self.cap.deltas_us) if self.cap else 0},1"]
        elif line.startswith("M,"):
            cap = self.cap or Capture(1, [], int(line[2:]) * 1000.0)
            out = dump_lines(cap)
        elif line.startswith("T,") and self.reply is not None:     # bản 1.1: la bàn giả trả 2 byte / lần
            _, hx, baud, ms, n, gap = line.split(",")
            baud, ms, n, gap = int(baud), int(ms), int(n), int(gap)
            vals = [self.reply + 37 * k for k in range(n)]
            msgs = [[(v >> 8) & 0xFF, v & 0xFF] for v in vals]
            lead = 2.0 + len(hx) // 2 * 10 * 1000.0 / baud / 1000.0 + 0.05
            cap = synth_capture(msgs, baud, gap, lead_ms=lead)
            cap.elapsed_us = ms * 1000.0
            out = [f"W,{n},4000,{gap * 2000}" + ",0" * n] + dump_lines(cap)
        else:
            out = ["A,ERR,CMD"]
        os.write(self.master, ("\n".join(out) + "\n").encode("ascii"))

    def _run(self):
        buf = b""
        while not self._stop.is_set():
            r, _, _ = select.select([self.master], [], [], 0.05)
            if not r:
                continue
            try:
                buf += os.read(self.master, 1024)
            except OSError:
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                if line:
                    self.rx.append(line)
                    self._reply(line)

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


PROBE = ROOT / "tools" / "le_compass_probe.py"


@posix_only
def test_probe_tool_measures_saves_and_reanalyses():
    cap = synth_capture(_msgs(), 19200, 25, fmt=(8, "E", 1), jitter_us=0.5)
    with FakeSniffer(cap) as fs:
        r = run_script([PROBE, "--port", fs.port], timeout=60)
        rx = list(fs.rx)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "LE_SNIFFER" in r.stdout and "19200" in r.stdout and "Kiểu khung khớp ≥ 98 %: 8E1" in r.stdout
    import importlib.util
    spec = importlib.util.spec_from_file_location("le_probe", PROBE)
    probe = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(probe)
    assert probe.done_note() in r.stdout
    assert ("GIỮ NGUYÊN dây la bàn" if cfg.LE_COMPASS_ENABLE else "RÚT dây TX la bàn khỏi A4") in r.stdout
    assert rx == ["?", "L", "M,3000"]                     # chỉ hỏi / đo – không gửi lệnh nào khác
    saved = re.search(r"Đã lưu: (\S+)", r.stdout).group(1)
    try:
        text = open(saved, encoding="utf-8").read()
        assert "--- DỮ LIỆU THÔ ---" in text and "\nZ\n" in text
        again = run_script([PROBE, "--file", saved], timeout=60)
        assert again.returncode == 0 and "Kiểu khung khớp ≥ 98 %: 8E1" in again.stdout
    finally:
        os.remove(saved)


@posix_only
def test_probe_tool_without_signal_and_with_robot_firmware():
    with FakeSniffer(None) as fs:
        r = run_script([PROBE, "--port", fs.port, "--no-save", "--ms", "500"], timeout=60)
    assert r.returncode == 0 and "KHÔNG CÓ TÍN HIỆU" in r.stdout and "Đã lưu" not in r.stdout
    from robot.fake_arduino import FakeArduino
    fa = FakeArduino(cfg, fwconfig.config_hash(cfg)).start()
    try:
        r = run_script([PROBE, "--port", fa.port, "--no-save"], timeout=60)
    finally:
        fa.stop()
    assert r.returncode != 0
    assert "FIRMWARE ROBOT" in r.stderr and "--sniffer" in r.stderr
    assert not any(s[:2] in ("M,", "W,", "O,") for s in fa.rx_lines)


@posix_only
def test_motor_test_refuses_to_drive_under_sniffer():
    tool = ROOT / "tools" / "motor_test.py"
    with FakeSniffer(None) as fs:
        r = run_script([tool, "--port", fs.port, "params"], timeout=60)
        r2 = run_script([tool, "--port", fs.port, "dir"], timeout=60)
        rx = list(fs.rx)
    assert r.returncode == 0, r.stderr[-500:]
    assert "BẢN CHẨN ĐOÁN" in r.stdout and "CHƯA chạy firmware robot" in r.stdout and "mục 8" in r.stdout
    assert r2.returncode != 0 and "BẢN CHẨN ĐOÁN" in r2.stderr
    assert not any(s[:1] in ("O", "W", "Q", "D", "P") for s in rx)    # không quay bánh, không đọc tham số


# ---------------------------------------------------------------------
# ROBOT MENU mục 5: phân biệt cảm biến hướng
# ---------------------------------------------------------------------
def _motor_test():
    spec = importlib.util.spec_from_file_location("motor_test_mod", ROOT / "tools" / "motor_test.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.parametrize("sensor,imu_enable,le_enable,who,yaw_ok,expect,absent,ok", [
    ("mpu6050_i2c", True, False, 0x68, True, ["MPU6050 I2C  : CÓ (WHO_AM_I = 0x68)"], ["LE COMPASS"], True),
    ("mpu6050_i2c", True, False, 0, True, ["KHÔNG THẤY", "SDA->A4, SCL->A5"], [], False),
    ("le_compass_v2", False, True, 0, True, ["LE COMPASS V2", "UART 115200", "Đọc la bàn   : CÓ – góc hiện tại 12.5°"],
     ["SDA->A4", "KHÔNG ĐỌC"], True),
    ("le_compass_v2", False, True, 0, False, ["LE COMPASS V2", "KHÔNG ĐỌC ĐƯỢC", "A5->cầu phân áp->RX"],
     ["SDA->A4"], False),
    ("le_compass_v2", True, False, 0, True, ["LE COMPASS V2", "KHÔNG phải I2C", "LE_COMPASS_ENABLE = False",
                                             "BẬT I2C trên A4/A5", "KHÔNG nối TX/RX"], ["SDA->A4"], True),
    ("le_compass_v2", False, False, 0, True, ["LE COMPASS V2", "ROBOT MENU 10 -> 1"], ["BẬT I2C", "SDA->A4"], True),
    ("none", True, False, 0, True, ["không dùng"], ["SDA->A4"], True),
])
def test_describe_arduino_heading_sensor(monkeypatch, capsys, sensor, imu_enable, le_enable, who, yaw_ok, expect,
                                         absent, ok):
    mt = _motor_test()
    monkeypatch.setattr(mt.cfg, "HEADING_SENSOR", sensor)
    monkeypatch.setattr(mt.cfg, "IMU_ENABLE", imu_enable)
    monkeypatch.setattr(mt.cfg, "LE_COMPASS_ENABLE", le_enable)
    link = types.SimpleNamespace(port="/dev/ttyACM0", info={"name": "ROBOT_FW", "version": "1.1.0",
                                                            "hash": fwconfig.config_hash(mt.cfg), "imu": who},
                                 telemetry=types.SimpleNamespace(yaw=12.5, yaw_ok=yaw_ok))
    assert mt.describe_arduino(link) is ok
    out = capsys.readouterr().out
    for s in expect:
        assert s in out, out
    for s in absent:
        assert s not in out, out


def test_imu_command_points_to_le_compass_tool(monkeypatch):
    mt = _motor_test()
    monkeypatch.setattr(mt.cfg, "HEADING_SENSOR", "le_compass_v2")
    monkeypatch.setattr(mt.cfg, "LE_COMPASS_ENABLE", False)          # firmware không đọc la bàn
    monkeypatch.setattr(mt.cfg, "IMU_ENABLE", False)
    link = types.SimpleNamespace(info={"imu": 0})
    with pytest.raises(SystemExit, match="LE COMPASS V2") as e:
        mt.cmd_imu(link, types.SimpleNamespace(seconds=1))
    assert "le_compass_probe.py" in str(e.value) and "KHÔNG nối TX/RX vào A4/A5" in str(e.value)


def test_config_heading_sensor_does_not_change_firmware_hash():
    assert cfg.HEADING_SENSOR in ("le_compass_v2", "mpu6050_i2c", "none")
    assert "HEADING_SENSOR" not in fwconfig.header_body(cfg)
    other = types.SimpleNamespace(**{k: getattr(cfg, k) for k in dir(cfg) if k.isupper()})
    other.HEADING_SENSOR = "mpu6050_i2c"
    assert fwconfig.config_hash(other) == fwconfig.config_hash(cfg)


# ---------------------------------------------------------------------
# flash_arduino.py --sniffer
# ---------------------------------------------------------------------
def test_flash_sniffer_uses_sniffer_sketch(monkeypatch, capsys):
    import sys
    import flash_arduino as fa
    calls = {}
    monkeypatch.setattr(fa, "find_cli", lambda explicit=None: "arduino-cli")
    monkeypatch.setattr(fa, "ensure_core", lambda cli: None)
    monkeypatch.setattr(fa, "run", lambda cmd, check=True, capture=False: calls.setdefault("compile", cmd))
    monkeypatch.setattr(fa, "upload", lambda cli, port, sketch=None, **k: calls.setdefault("upload", sketch) or True)
    monkeypatch.setattr(fa, "verify", lambda port, expected, ident="I,ROBOT_FW": calls.setdefault(
        "verify", (expected, ident)) is not None)
    monkeypatch.setattr(fa.fwconfig, "write_header", lambda c: pytest.fail("không được sinh config_gen.h"))
    import robot.serial_link as sl
    monkeypatch.setattr(sl, "port_problem", lambda p: None)
    monkeypatch.setattr(sys, "argv", ["flash_arduino.py", "--sniffer", "--port", "/dev/ttyACM0"])
    assert fa.main() == 0
    assert calls["compile"][-1] == str(fa.SNIFFER_DIR) and calls["upload"] == fa.SNIFFER_DIR
    assert calls["verify"] == (None, "I,LE_SNIFFER")
    out = capsys.readouterr().out
    assert "KHÔNG phải firmware robot" in out
    assert ("giữ nguyên dây la bàn" if fa.cfg.LE_COMPASS_ENABLE else "rút dây TX la bàn khỏi A4") in out
    assert (fa.SNIFFER_DIR / "le_compass_sniffer.ino").exists()


def test_flash_robot_firmware_warns_about_a4(monkeypatch, capsys):
    import sys
    import flash_arduino as fa
    monkeypatch.setattr(fa, "find_cli", lambda explicit=None: None)       # dừng sau bước sinh cấu hình
    monkeypatch.setattr(fa.fwconfig, "write_header", lambda c: "b4960a64")
    monkeypatch.setattr(fa.cfg, "IMU_ENABLE", True)
    monkeypatch.setattr(sys, "argv", ["flash_arduino.py"])
    assert fa.main() == 2
    assert "KHÔNG để dây TX của la bàn LE COMPASS V2 ở A4" in capsys.readouterr().out


# ---------------------------------------------------------------------
# main.py: chỉ dùng góc khi firmware thật sự đọc la bàn (không tạo góc giả)
# ---------------------------------------------------------------------
def test_main_uses_yaw_only_when_firmware_reads_compass():
    import time
    import main
    app = main.RobotApp.__new__(main.RobotApp)
    app.args = types.SimpleNamespace(no_compass=False)
    app.compass = None
    now = time.monotonic()
    tel = types.SimpleNamespace(yaw=37.0, yaw_ok=True, rx_time=now)
    for src in ("le_compass_v2", "imu"):                            # firmware đọc la bàn LE / MPU-6050
        app.yaw_src = src
        assert app._yaw(tel, now) == 37.0
        assert app._yaw(tel, now + 2.0) is None                     # dữ liệu cũ > 1 s -> mất góc
        assert app._yaw(types.SimpleNamespace(yaw=37.0, yaw_ok=False, rx_time=now), now) is None
    for src in ("le_compass_v2_off", "none"):                       # LE_COMPASS_ENABLE = False / không cảm biến
        app.yaw_src = src
        assert app._yaw(tel, now) is None


@posix_only
def test_probe_tool_send_command_reports_two_byte_replies():
    """--send 7a: phát 'z' 20 lần (bản 1.1), báo trả lời 2 byte và cách hiểu THEO TÀI LIỆU THẾ GIỚI CHIP."""
    with FakeSniffer(None, ident="I,LE_SNIFFER,1.1,00000000,0,0,0", reply=1234) as fs:
        r = run_script([PROBE, "--port", fs.port, "--send", "7a"], timeout=60)
        rx = list(fs.rx)
    assert r.returncode == 0, r.stdout + r.stderr
    assert rx == ["?", "L", "T,7A,115200,532,20,25"]
    assert "Có trả lời: 20/20 lần | độ dài: 2 byte × 20" in r.stdout
    assert "THEO TÀI LIỆU THẾ GIỚI CHIP" in r.stdout and "1234 -> 123.4°" in r.stdout
    saved = re.search(r"Đã lưu: (\S+)", r.stdout).group(1)
    try:
        again = run_script([PROBE, "--file", saved], timeout=60)          # phân tích lại: nhớ lệnh T trong file
        assert again.returncode == 0 and "Có trả lời: 20/20 lần" in again.stdout
    finally:
        os.remove(saved)
    with FakeSniffer(None) as fs:                                         # bản 1.0: chưa có lệnh phát -> từ chối
        r = run_script([PROBE, "--port", fs.port, "--send", "7a", "--no-save"], timeout=60)
        rx = list(fs.rx)
    assert r.returncode != 0 and "cần 1.1" in r.stderr and not any(x.startswith("T,") for x in rx)
