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
    python tools/le_compass_probe.py --send 7a       # (bản chẩn đoán 1.1) phát 'z' 20 lần ra A5, ghi trả lời trên A4
Mặc định công cụ KHÔNG gửi gì tới la bàn. --send chỉ dùng khi đã nối A5 -> 4,7k -> RX la bàn + cầu chia áp
4,7k + 4,7k xuống GND (mức cao ~3,2 V). Không quay bánh.
Xong việc: nạp lại firmware robot (ROBOT MENU mục 8). LE_COMPASS_ENABLE = True -> GIỮ NGUYÊN dây la bàn;
IMU_ENABLE = True (I2C) -> phải RÚT dây TX khỏi A4 và dây A5 khỏi cầu phân áp trước khi nạp.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_DIR))

from robot import config as cfg  # noqa: E402
from robot.uart_probe import analyze, match_replies, parse_dump, parse_sends, reply_report  # noqa: E402

SNIFFER_NAME = "LE_SNIFFER"
NEED_SNIFFER = ("Arduino đang chạy FIRMWARE ROBOT, chưa phải bản chẩn đoán la bàn.\n"
                "  -> Nạp bản chẩn đoán: python flash_arduino.py --sniffer   (ROBOT MENU mục 10 -> 1, gõ c)")


def done_note() -> str:
    """Lời nhắc khi đo xong – theo cách firmware robot dùng A4/A5 (robot/config.py)."""
    try:
        from robot import config as _cfg
        if getattr(_cfg, "LE_COMPASS_ENABLE", False):
            return "Xong việc: nạp lại firmware robot (ROBOT MENU mục 8) – GIỮ NGUYÊN dây la bàn (firmware đọc la bàn qua A4/A5)."
    except Exception:
        pass
    return "Xong việc: RÚT dây TX la bàn khỏi A4 (và dây A5), rồi nạp lại firmware robot (ROBOT MENU mục 8)."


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


def capture(port: str, ms: int, tcmd: str = None):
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
        if tcmd:
            if ident.split(",")[2] < "1.1":
                raise SystemExit(f"Bản chẩn đoán {ident.split(',')[2]} chưa có lệnh phát (cần 1.1): "
                                 "python flash_arduino.py --sniffer")
            print(f"Đang ghi tín hiệu {ms} ms và phát lệnh: {tcmd}", flush=True)
            ser.write(f"{tcmd}\n".encode("ascii"))
        else:
            print(f"Đang ghi tín hiệu {ms} ms ...", flush=True)
            ser.write(f"M,{ms}\n".encode("ascii"))
        dump = _read_until(ser, lambda s: s == "Z" or s.startswith("A,ERR"), ms / 1000.0 + 15.0)
        if dump and dump[-1].startswith("A,ERR"):
            raise SystemExit(f"Bản chẩn đoán từ chối lệnh: {dump[-1]}")
        dump = [s for s in dump if s[:2] in ("S,", "D,", "W,") or s == "Z"]
        if not dump or dump[-1] != "Z":
            raise SystemExit("Không nhận đủ dữ liệu từ bản chẩn đoán (mất kết nối USB?) – thử lại.")
        return ident, act, dump
    finally:
        ser.close()


def load_file(path: Path):
    lines = path.read_text(encoding="utf-8").splitlines()
    try:
        i = next(k for k, s in enumerate(lines) if s.startswith(("W,", "S,")))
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
    ap.add_argument("--send", default=None, help="(bản 1.1) byte hex phát ra A5 mỗi lần, vd 7a = 'z'")
    ap.add_argument("--send-baud", type=int, default=115200, help="tốc độ phát ra A5 (mặc định 115200)")
    ap.add_argument("--repeat", type=int, default=20, help="số lần phát (1..20), mặc định 20")
    ap.add_argument("--gap", type=int, default=25, help="khoảng cách giữa 2 lần phát (ms), mặc định 25")
    args = ap.parse_args()

    tcmd, tx = None, b""
    if args.send:
        try:
            tx = bytes.fromhex(args.send)
        except ValueError:
            raise SystemExit("--send phải là số hex, vd 7a") from None
        if not 1 <= len(tx) <= 4 or not 1 <= args.repeat <= 20 or not 2 <= args.gap <= 1000:
            raise SystemExit("--send 1..4 byte, --repeat 1..20, --gap 2..1000 ms")
        args.ms = min(8000, 2 + args.repeat * args.gap + 30)
        tcmd = f"T,{tx.hex().upper()},{args.send_baud},{args.ms},{args.repeat},{args.gap}"

    if args.file:
        dump, header = load_file(Path(args.file)), [f"Phân tích lại: {args.file}"]
        hdr = Path(args.file).read_text(encoding="utf-8").splitlines()
        cmd_line = next((h for h in hdr if h.startswith("Lệnh T: ")), None)
        if cmd_line and not tcmd:
            tcmd = cmd_line[len("Lệnh T: "):].strip()
            f = tcmd.split(",")
            tx, args.send_baud = bytes.fromhex(f[1]), int(f[2])
    else:
        port = args.port or (cfg.SERIAL_PORT if cfg.SERIAL_PORT != "auto" else None)
        if port is None:
            from robot.serial_link import describe_ports, find_arduino_port
            port = find_arduino_port()
            if port is None:
                raise SystemExit(f"Không tìm thấy Arduino. Các cổng đang có:\n{describe_ports()}")
        from robot.serial_link import PortError
        try:
            ident, act, dump = capture(port, max(10, min(8000, args.ms)), tcmd)
        except PortError as exc:
            raise SystemExit(str(exc)) from None
        header = [f"Thời điểm: {time.strftime('%Y-%m-%d %H:%M:%S')}", f"Cổng: {port}", f"Bản chẩn đoán: {ident}",
                  f"Hoạt động A4 (1 s): {act or 'không đọc được'}"] + ([f"Lệnh T: {tcmd}"] if tcmd else [])

    cap = parse_dump(dump)
    info, report = analyze(cap)
    print()
    print("=" * 70)
    print(" KẾT QUẢ ĐO LA BÀN LE COMPASS V2 (chân TX -> A4)")
    print("=" * 70)
    for s in report:
        print(s)
    if tcmd:
        sends = parse_sends(dump)
        data = [bv for m in info.get("messages", []) for bv in m]
        replies = match_replies(data, sends, len(tx), args.send_baud, cap.elapsed_us)
        _, rrep = reply_report(replies, tx, args.send_baud)
        if not info.get("messages") and info.get("signal"):
            rrep.insert(0, "(Có xung nhưng chưa giải mã được byte -> xem phần phân tích ở trên.)")
        print("-" * 70)
        for s in rrep:
            print(s)
        report += ["", "--- HỎI – ĐÁP ---"] + rrep
    print("-" * 70)
    print("Đây là SỐ ĐO; ý nghĩa từng byte (góc, đơn vị, tổng kiểm tra...) phải lấy từ tài liệu nhà sản xuất.")

    if not args.file and not args.no_save:
        out_dir = PROJECT_DIR / cfg.LOG_DIR
        out_dir.mkdir(exist_ok=True)
        path = out_dir / time.strftime("le_compass_%Y%m%d_%H%M%S.txt")
        path.write_text("\n".join(header + ["", "--- BÁO CÁO ---"] + report + ["", "--- DỮ LIỆU THÔ ---"] + dump)
                        + "\n", encoding="utf-8")
        print(f"Đã lưu: {path}  (gửi file này cho người viết code)")
    print(done_note())
    return 0


if __name__ == "__main__":
    sys.exit(main())
