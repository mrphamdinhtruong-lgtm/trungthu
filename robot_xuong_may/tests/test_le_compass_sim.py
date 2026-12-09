# -*- coding: utf-8 -*-
"""
BẢN CHẨN ĐOÁN LA BÀN (firmware/le_compass_sniffer) CHẠY TRÊN ATmega328P MÔ PHỎNG (simavr).
Tín hiệu UART THỬ (không phải giao thức LE COMPASS – chưa có tài liệu) đưa vào chân A4 với thời điểm chính xác
tới chu kỳ máy; kết quả ghi được đưa qua robot/uart_probe.py và so với dữ liệu đã phát.
Kiểm tra: đo đúng 1200…115200 baud, báo "quá nhanh" ở 230400, các chân L298N luôn LOW, lệnh của firmware robot
(W/O/C/D) bị từ chối, millis() chạy lại sau khi ghi. Thiếu công cụ (avr-gcc, Arduino core, simavr) -> bỏ qua.
"""
import re
import subprocess
from pathlib import Path

import pytest

from conftest import ROOT
from robot.uart_probe import analyze, parse_dump
from test_firmware_sim import _need, build_sketch

HIL = Path(__file__).parent / "firmware_sim" / "compass_hil.c"
SKETCH = ROOT / "firmware" / "le_compass_sniffer" / "le_compass_sniffer.ino"


@pytest.fixture(scope="module")
def sim(tmp_path_factory):
    _need()
    out = tmp_path_factory.mktemp("sniffer")
    elf = build_sketch(out, SKETCH, wire=False)
    size = subprocess.run(["avr-size", "-C", "--mcu=atmega328p", str(elf)], capture_output=True, text=True).stdout
    data = int(re.search(r"Data:\s+(\d+)", size).group(1))
    assert data <= 1700, f"RAM tĩnh {data} byte – còn quá ít cho ngăn xếp (UNO có 2048 byte)"
    exe = out / "compass_hil"
    subprocess.run(["gcc", "-O2", "-o", str(exe), str(HIL), "-lsimavr", "-lelf", "-lm"], check=True, capture_output=True)
    return exe, elf


def _run(sim, baud, fmt="8N1", nbyte=10, period_ms=20, cap_ms=1000, fill="-", *extra):
    exe, elf = sim
    r = subprocess.run([str(exe), str(elf), str(baud), fmt, str(nbyte), str(period_ms), str(cap_ms), fill, *extra],
                       capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stdout[-2000:]
    out = r.stdout
    assert "MOTOR_PINS_OUTPUT 1" in out and "MOTOR_HIGH 0" in out          # L298N: OUTPUT, luôn LOW
    assert re.search(r"<- I,LE_SNIFFER,", out)
    assert len(re.findall(r"<- L,\d+,[01]$", out, re.M)) == 2, out[-1500:]   # lệnh L sau khi ghi: millis() chạy lại
    dump = [m.group(1) for m in re.finditer(r"^[\d.]+ <- ([SDZ](?:,.*)?)$", out, re.M)]
    truth = [bytes.fromhex(m.group(1).replace(" ", "")) for m in re.finditer(r"^TX [\d.]+ (.*)$", out, re.M)]
    return out, parse_dump(dump), truth


@pytest.mark.parametrize("baud,fmt,nbyte,period", [
    (1200, "8N1", 4, 100), (9600, "8N1", 10, 20), (19200, "8E1", 12, 25), (38400, "8O1", 10, 10),
    (115200, "8N1", 20, 10),
])
def test_sniffer_measures_baud_frame_and_bytes(sim, baud, fmt, nbyte, period):
    _, cap, truth = _run(sim, baud, fmt, nbyte, period)
    info, rep = analyze(cap)
    assert cap.dropped == 0
    assert info["baud"].nearest == baud and abs(info["baud"].dev_pct) < 1.5, rep
    assert info["consistent"] == [fmt], rep
    whole = [bytes(v for _, v in m) for m in info["messages"] if len(m) == nbyte]
    assert len(whole) >= 2 and all(m in truth for m in whole), rep        # từng byte đúng như đã phát


def test_sniffer_keeps_up_with_densest_115200_stream(sim):
    """0x55 liên tục ở 115200 baud: cứ 8,7 µs có 1 cạnh – ngắt phải kịp ghi hết (không bỏ cạnh nào)."""
    _, cap, _ = _run(sim, 115200, "8N1", 200, 20, 1000, "55")
    assert cap.full and cap.dropped == 0
    br = analyze(cap)[0]["baud"]
    assert br.nearest == 115200 and abs(br.dev_pct) < 1.5


def test_sniffer_reports_too_fast_at_230400(sim):
    _, cap, _ = _run(sim, 230400, "8N1", 20, 10)
    _, rep = analyze(cap)
    assert cap.dropped > 20 and any("QUÁ NHANH" in s for s in rep)


def test_sniffer_without_signal_and_rejects_robot_commands(sim):
    out, cap, _ = _run(sim, 0, "8N1", 10, 20, 300, "-", "W,50,50,50,50", "O,0.5,0.5,0.5,0.5", "C,2", "D,0", "E,0")
    assert out.count("<- A,ERR,CMD") == 5                                  # lệnh robot: từ chối, động cơ không chạy
    assert re.search(r"<- L,0,1$", out, re.M)
    info, rep = analyze(cap)
    assert info["signal"] is False and any("KHÔNG CÓ TÍN HIỆU" in s for s in rep)


# ---------------------------------------------------------------------
# Bản 1.1: lệnh T (phát ra A5, ghi trả lời trên A4) với LA BÀN GIẢ kiểu hỏi – đáp
# (mô hình theo tài liệu "La Bàn V2" của Thế Giới Chip: nhận 'z' -> trả 2 byte cao, thấp)
# ---------------------------------------------------------------------
RESP_HIL = Path(__file__).parent / "firmware_sim" / "compass_resp_hil.c"


@pytest.fixture(scope="module")
def resp_sim(sim, tmp_path_factory):
    _, elf = sim
    exe = tmp_path_factory.mktemp("resp") / "compass_resp_hil"
    subprocess.run(["gcc", "-O2", "-o", str(exe), str(RESP_HIL), "-lsimavr", "-lelf", "-lm"], check=True,
                   capture_output=True)
    return exe, elf


def _run_resp(resp_sim, baud, cmd, lat_us, tcmd, *extra):
    exe, elf = resp_sim
    r = subprocess.run([str(exe), str(elf), str(baud), cmd, str(lat_us), tcmd, *extra],
                       capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stdout[-2000:]
    out = r.stdout
    assert "MOTOR_PINS_OUTPUT 1" in out and "MOTOR_HIGH 0" in out
    assert "A5_IDLE_OK 1" in out                                   # A5 là ngõ ra, nghỉ ở mức 1
    assert re.search(r"<- I,LE_SNIFFER,1\.1,", out)
    dump = [m.group(1) for m in re.finditer(r"^[\d.]+ <- ([WSDZ](?:,.*)?)$", out, re.M)]
    t_cmd = float(re.findall(r"^([\d.]+) -> T,", out, re.M)[-1])
    # trước lệnh T: lúc Arduino khởi động A5 chưa là ngõ ra -> RX la bàn bị kéo xuống 0 (1 byte rác như mạch thật)
    rxc = [m.group(2) for m in re.finditer(r"^RXC ([\d.]+) (.*)$", out, re.M) if float(m.group(1)) / 1e3 > t_cmd]
    jit = float(re.search(r"^JIT ([\d.]+)$", out, re.M).group(1))
    return out, dump, rxc, jit


@pytest.mark.parametrize("baud,lat_us", [(115200, 3), (115200, 60), (115200, 2000), (9600, 100)])
def test_sniffer_sends_command_and_records_two_byte_reply(resp_sim, baud, lat_us):
    from robot.uart_probe import match_replies, parse_sends, reply_report
    n, gap = 20, 25
    ms = 2 + n * gap + 30
    out, dump, rxc, jit = _run_resp(resp_sim, baud, "7A", lat_us, f"T,7A,{baud},{ms},{n},{gap}")
    assert rxc == ["7A"] * n, rxc                                  # la bàn giả nhận đúng 20 lần 'z', không lỗi khung
    assert jit < 0.15, jit                                         # cạnh phát lệch lưới bit < 15 %
    cap = parse_dump(dump)
    assert cap.dropped == 0
    info, rep = analyze(cap)
    assert info["baud"].nearest == baud and info["consistent"][0] == "8N1", rep
    sends = parse_sends(dump)
    assert len(sends) == n and all(abs((b - a) - gap * 1000) < 200 for a, b in zip(sends, sends[1:]))
    data = [bv for m in info["messages"] for bv in m]
    replies = match_replies(data, sends, 1, baud, cap.elapsed_us)
    rinfo, rrep = reply_report(replies, b"z", baud)
    assert rinfo["two_byte"] == n, rrep
    assert rinfo["values"] == [1234 + 37 * k for k in range(n)], rrep
    # la bàn giả trả lời ở giữa bit stop + lat_us; công cụ đo từ HẾT bit stop -> lat_us - 0,5 bit
    # (sai số đo ±5 µs: trễ vào ngắt + lượng tử 0,5 µs – đủ để thiết kế thời gian chờ trả lời)
    exp = lat_us - 0.5 * 1e6 / baud
    assert all(abs(r.latency_us - exp) < 5.0 for r in replies), [r.latency_us for r in replies]
    assert any("KHỚP" in s for s in rrep) and any("THẾ GIỚI CHIP" in s for s in rrep)


def test_sniffer_rejects_bad_send_arguments(resp_sim):
    out, _, rxc, _ = _run_resp(resp_sim, 115200, "7A", 50, "T,7A,300,100", "T,ZZ,115200,100", "T,7A,115200,100,21,25")
    assert out.count("<- A,ERR,ARG") == 3 and rxc == []           # sai tham số: không phát gì
