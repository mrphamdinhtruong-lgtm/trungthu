#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ĐO TÍN HIỆU LA BÀN LE COMPASS V2 để XÁC ĐỊNH tốc độ baud + khung dữ liệu (chưa có tài liệu nhà sản xuất).

Đấu dây (CHỈ 3 dây – chân RX của la bàn KHÔNG nối):
    LE COMPASS V2   ->  Arduino UNO
    GND             ->  GND
    +5V             ->  5V
    TX              ->  điện trở 1 kΩ  ->  A4
Arduino phải đang chạy BẢN CHẨN ĐOÁN (không điều khiển động cơ, không dùng I2C):
    python flash_arduino.py --sniffer           (ROBOT MENU mục 10 -> 1 làm hộ)

Dùng:
    python tools/le_compass_probe.py                 # ghi 3 s, in báo cáo, lưu logs/le_compass_<ngày_giờ>.txt
    python tools/le_compass_probe.py --ms 6000       # ghi lâu hơn (bản tin thưa)
    python tools/le_compass_probe.py --file logs/le_compass_20261208_201500.txt   # phân tích lại file đã lưu
Công cụ KHÔNG tính góc, KHÔNG gửi gì tới la bàn, KHÔNG quay bánh.
Xong việc: rút dây TX la bàn khỏi A4 rồi nạp lại firmware robot (ROBOT MENU mục 8).
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_DIR))

from robot import config as cfg  # noqa: E402
from robot.uart_probe import analyze, parse_dump  # noqa: E402

SNIFFER_NAME = "LE_SNIFFER"
NEED_SNIFFER = ("Arduino đang chạy FIRMWARE ROBOT, chưa phải bản chẩn đoán la bàn.\n"
                "  -> Nạp bản chẩn đoán: python flash_arduino.py --sniffer   (ROBOT MENU mục 10 -> 1, gõ c)")


def _read_until(ser, stop, timeout_s: float):
    """Đọc từng dòng tới khi stop(dòng) đúng hoặc hết giờ -> danh sách dòng."""
    out, t0 = [], time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        ln = ser.readline().decode("ascii", errors="replace").strip()
        if not ln:
            continue
        out.append(ln)
        if stop(ln):
            break
    return out


def open_sniffer(port: str):
    import serial  # pyserial
    from robot.serial_link import PortError, port_help
    try:
        ser = serial.Serial(port, 115200, timeout=0.2, write_timeout=1.0)
    except (serial.SerialException, OSError) as exc:
        raise PortError(port_help(port, exc)) from None
    time.sleep(2.0)                                    # mở cổng làm UNO tự reset -> chờ khởi động
    ser.reset_input_buffer()
    ident = None
    for _ in range(3):
        ser.write(b"?\n")
        lines = _read_until(ser, lambda s: s.startswith("I,"), 1.5)
        ident = next((s for s in lines if s.startswith("I,")), None)
        if ident:
            break
    return ser, ident


def capture(port: str, ms: int):
    ser, ident = open_sniffer(port)
    try:
        if ident is None:
            raise SystemExit(f"Arduino ở {port} không trả lời. Kiểm tra cáp USB; nạp bản chẩn đoán: "
                             "python flash_arduino.py --sniffer")
        if not ident.startswith(f"I,{SNIFFER_NAME},"):
            raise SystemExit(f"Arduino trả lời: {ident}\n{NEED_SNIFFER}")
        print(f"Bản chẩn đoán: {ident}")
        ser.write(b"L\n")
        act = next((s for s in _read_until(ser, lambda s: s.startswith("L,"), 3.0) if s.startswith("L,")), None)
        if act:
            n, lvl = act.split(",")[1:3]
            print(f"Hoạt động trên A4 trong 1 s: {n} cạnh xung | mức hiện tại: {lvl}")
        print(f"Đang ghi tín hiệu {ms} ms ...", flush=True)
        ser.write(f"M,{ms}\n".encode("ascii"))
        dump = _read_until(ser, lambda s: s == "Z", ms / 1000.0 + 15.0)
        dump = [s for s in dump if s[:2] in ("S,", "D,") or s == "Z"]
        if not dump or dump[-1] != "Z":
            raise SystemExit("Không nhận đủ dữ liệu từ bản chẩn đoán (mất kết nối USB?) – thử lại.")
        return ident, act, dump
    finally:
        ser.close()


def load_file(path: Path):
    lines = path.read_text(encoding="utf-8").splitlines()
    try:
        i = next(k for k, s in enumerate(lines) if s.startswith("S,"))
        j = next(k for k in range(i, len(lines)) if lines[k].strip() == "Z")
    except StopIteration:
        raise SystemExit(f"{path}: không có dữ liệu thô (dòng S,... đến Z)") from None
    return [s.strip() for s in lines[i:j + 1]]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="cổng Arduino (mặc định: tự dò)")
    ap.add_argument("--ms", type=int, default=3000, help="thời gian ghi (ms, 10..8000), mặc định 3000")
    ap.add_argument("--file", default=None, help="phân tích lại file đã lưu (không cần Arduino)")
    ap.add_argument("--no-save", action="store_true", help="không lưu file báo cáo")
    args = ap.parse_args()

    if args.file:
        dump, header = load_file(Path(args.file)), [f"Phân tích lại: {args.file}"]
    else:
        port = args.port or (cfg.SERIAL_PORT if cfg.SERIAL_PORT != "auto" else None)
        if port is None:
            from robot.serial_link import describe_ports, find_arduino_port
            port = find_arduino_port()
            if port is None:
                raise SystemExit(f"Không tìm thấy Arduino. Các cổng đang có:\n{describe_ports()}")
        from robot.serial_link import PortError
        try:
            ident, act, dump = capture(port, max(10, min(8000, args.ms)))
        except PortError as exc:
            raise SystemExit(str(exc)) from None
        header = [f"Thời điểm: {time.strftime('%Y-%m-%d %H:%M:%S')}", f"Cổng: {port}", f"Bản chẩn đoán: {ident}",
                  f"Hoạt động A4 (1 s): {act or 'không đọc được'}"]

    cap = parse_dump(dump)
    _, report = analyze(cap)
    print()
    print("=" * 70)
    print(" KẾT QUẢ ĐO LA BÀN LE COMPASS V2 (chân TX -> A4)")
    print("=" * 70)
    for s in report:
        print(s)
    print("-" * 70)
    print("Đây là SỐ ĐO; ý nghĩa từng byte (góc, đơn vị, tổng kiểm tra...) phải lấy từ tài liệu nhà sản xuất.")

    if not args.file and not args.no_save:
        out_dir = PROJECT_DIR / cfg.LOG_DIR
        out_dir.mkdir(exist_ok=True)
        path = out_dir / time.strftime("le_compass_%Y%m%d_%H%M%S.txt")
        path.write_text("\n".join(header + ["", "--- BÁO CÁO ---"] + report + ["", "--- DỮ LIỆU THÔ ---"] + dump)
                        + "\n", encoding="utf-8")
        print(f"Đã lưu: {path}  (gửi file này cho người viết code)")
    print("Xong việc: RÚT dây TX la bàn khỏi A4, rồi nạp lại firmware robot (ROBOT MENU mục 8).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
