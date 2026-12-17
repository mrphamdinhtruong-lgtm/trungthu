#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
CÔNG CỤ THỬ ĐỘNG CƠ / CON QUAY / NHẬN DẠNG / CHỈNH SAC-DOB
(chạy trên Pi hoặc laptop nối Arduino, TẮT main.py trước; Windows thêm --port COM5 TRƯỚC tên lệnh)

  python tools/motor_test.py dir                 # quay lần lượt từng bánh -> kiểm tra chiều quay & encoder
  python tools/motor_test.py count --turns 10    # quay tay bánh 10 vòng -> kiểm tra GEAR_RATIO
  python tools/motor_test.py live                # quay tay / lay dây: số vòng 4 bánh + nguồn Pi mỗi 2 s (tìm encoder chập chờn)
  python tools/motor_test.py enc                 # CẤP ĐIỆN động cơ (kê robot lên): chạy vòng hở từng bánh, đọc encoder cả 4 bánh
  python tools/motor_test.py fix --wheel FR     # bánh không quay: giữ bánh chạy, hỏi từng số đo đồng hồ -> chỉ đúng chỗ hỏng
  python tools/motor_test.py pattern             # tiến/lùi/ngang/quay -> kiểm tra lắp con lăn mecanum
  python tools/motor_test.py load --load 25     # TRÊN SÀN có tải: tiến/lùi/trái/phải, đo lực động cơ + lệch hướng + nguồn Pi
  python tools/motor_test.py di --dai 1.0       # TRÊN SÀN có tải: đi thẳng ĐÚNG 1 m theo encoder, nhập số đo thước
                                                 # -> lưu hệ số quãng đường vào hieu_chinh.json (dừng đúng trạm)
  python tools/motor_test.py ident               # đo vùng chết PWM + nhận dạng Kn, tau_n (kê bánh lên)
  python tools/motor_test.py step --modes 0 1 2  # đáp ứng bậc thang PI / SAC / SAC+DOB -> CSV + đồ thị
  python tools/motor_test.py tune gie 8          # chỉnh tham số khi đang chạy (mất khi reset Arduino)
  python tools/motor_test.py params              # xem tham số hiện tại trên Arduino
  python tools/motor_test.py imu                 # thử con quay MPU-6050 TRẦN nối I2C: xoay robot TRÁI 90° bằng tay
                                                 # (la bàn LE COMPASS V2 là UART -> dùng tools/le_compass_probe.py)

AN TOÀN: kê robot lên (bánh không chạm sàn) cho dir/ident/step, trừ khi dùng --on-floor.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_DIR))

from robot import config as cfg  # noqa: E402
from robot import fwconfig  # noqa: E402
from robot.calib import apply_file, calib_path, new_odom_scale, save as save_calib  # noqa: E402
from robot.kinematics import MecanumKinematics  # noqa: E402
from robot.sac_dob import MODE_NAMES  # noqa: E402
from robot.serial_link import PortError, SerialLink, autorun_busy_msg  # noqa: E402

WHEELS = ("FL", "FR", "RL", "RR")
OUT_DIR = PROJECT_DIR / cfg.LOG_DIR


SNIFFER_NAME = "LE_SNIFFER"                     # bản chẩn đoán la bàn (firmware/le_compass_sniffer)
SNIFFER_NOTE = ("Arduino đang chạy BẢN CHẨN ĐOÁN la bàn LE COMPASS V2 (không phải firmware robot):\n"
                "  robot KHÔNG điều khiển được động cơ. Nạp lại firmware robot: ROBOT MENU mục 8\n"
                "  (LE_COMPASS_ENABLE = True: giữ nguyên dây la bàn; IMU_ENABLE = True: RÚT dây TX khỏi A4 trước).")


def heading_sensor() -> str:
    return getattr(cfg, "HEADING_SENSOR", "mpu6050_i2c")


def connect(port=None, allow_sniffer: bool = False) -> SerialLink:
    try:
        link = SerialLink(port or cfg.SERIAL_PORT, cfg.SERIAL_BAUD).open()
    except PortError as exc:
        raise SystemExit(str(exc))
    if link.info is None:
        hint = link.no_reply_hint()
        link.close()
        raise SystemExit(f"Arduino không trả lời ở cổng {link.port}.\n{hint}{pi_power_note()}")
    if link.info.get("name") == SNIFFER_NAME and not allow_sniffer:
        link.close()
        raise SystemExit(SNIFFER_NOTE)
    return link


def _throttled_value():
    """Giá trị vcgencmd get_throttled của Pi (int), None nếu không đọc được (không phải Raspberry Pi)."""
    import subprocess
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=3).stdout
        return int(out.strip().split("=")[1], 16)
    except Exception:
        return None


def pi_power_state() -> str:
    """Trạng thái nguồn Pi ngắn gọn cho lệnh live: 'ổn định' / 'THIẾU ĐIỆN' / 'đã từng thiếu' / '?'."""
    val = _throttled_value()
    if val is None:
        return "?"
    if val & 0x1:
        return "THIẾU ĐIỆN"
    return "đã từng thiếu" if val & 0x10000 else "ổn định"


def pi_power_note() -> str:
    """Raspberry Pi đang / đã thiếu điện (vcgencmd get_throttled) -> thêm 1 dòng nhắc; máy khác -> chuỗi rỗng."""
    import subprocess
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=3).stdout
        val = int(out.strip().split("=")[1], 16)
    except Exception:
        return ""
    if val & 0x1:
        return "\n  !! Pi ĐANG THIẾU ĐIỆN ngay lúc này -> cổng USB cấp điện yếu cho Arduino. Thay nguồn 5,1 V – 3 A chính hãng."
    if val & 0x10000:
        return "\n  !  Pi đã TỪNG thiếu điện từ lúc bật máy (ROBOT MENU mục 4) -> nên thay nguồn 5,1 V – 3 A chính hãng."
    return ""


class PiPowerMonitor:
    """Đo nguồn Pi mỗi 0,25 s, ghi theo từng lượt (vcgencmd get_throttled bit 0 = Pi ĐANG thiếu điện)."""

    def __init__(self):
        import threading
        self.stage = "đứng yên"
        self.data = {}                                     # lượt -> [số lần đo, số lần thiếu điện]
        self.ok = True                                     # False: không đọc được vcgencmd (không phải Pi)
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._th.start()
        return self

    def stop(self):
        self._stop.set()
        if self._th.is_alive():
            self._th.join()

    def _run(self):
        while not self._stop.is_set():
            v = _throttled_value()
            if v is None:
                self.ok = False
                return
            rec = self.data.setdefault(self.stage, [0, 0])
            rec[0] += 1
            if v & 0x1:
                rec[1] += 1
            time.sleep(0.25)

    def report(self, order) -> list:
        """In bảng nguồn Pi theo lượt; trả về danh sách lượt bị thiếu điện."""
        print("\nNGUỒN PI TRONG LÚC ĐỘNG CƠ CHẠY (đo mỗi 0,25 s):")
        if not self.ok or not self.data:
            print("  không đo được (máy này không có vcgencmd)")
            return []
        bad = []
        for name in list(order) + [k for k in self.data if k not in order]:
            if name in self.data:
                n, low = self.data[name]
                print(f"  {name:10s}: " + (f"ổn định ({n} lần đo)" if low == 0 else f"THIẾU ĐIỆN {low}/{n} lần đo"))
                if low:
                    bad.append(name)
        if bad:
            print(f"  -> Pi THIẾU ĐIỆN khi động cơ chạy ({', '.join(bad)}): nguồn dùng chung bị sụt áp. "
                  "Tách nguồn Pi riêng, hoặc dùng mạch hạ áp / adapter dòng lớn hơn, dây nguồn to và ngắn hơn.")
        else:
            print("  -> Nguồn dùng chung ĐỦ cho Pi trong suốt bài thử (không lần đo nào thiếu điện).")
        return bad


def hold(link, seconds, fn, rate=25.0):
    """Gọi fn(t) đều đặn trong `seconds` giây (giữ tín hiệu còn sống cho Arduino)."""
    t0 = time.monotonic()
    while True:
        t = time.monotonic() - t0
        if t >= seconds:
            return
        fn(t)
        time.sleep(1.0 / rate)


# ---------------------------------------------------------------------
def _yes_no(prompt: str) -> bool:
    """Hỏi có/không – nhận y/n, c/k, có/không, yes/no (gõ tiếng Việt có dấu hay không đều được)."""
    while True:
        a = input(prompt).strip().lower()
        if a[:1] in ("y", "c"):
            return True
        if a[:1] in ("n", "k"):
            return False
        print("      (gõ  c = có  hoặc  k = không)")


def _brake(link, seconds: float = 0.5) -> None:
    """Phanh cứng rồi nhả (E,1 -> E,0): bánh đang quay tự do không trôi tiếp, không phụ thuộc vòng điều khiển."""
    link.estop(True)
    time.sleep(seconds)
    link.estop(False)
    link.stop()


def cmd_dir(link, args):
    duty = args.duty
    print(f"Quay từng bánh TIẾN với duty {duty:.0%} trong 2 s. Bánh phải quay theo chiều đưa robot ĐI TỚI.")
    print("Đứng SAU robot nhìn về đầu robot: mép TRÊN bánh chạy RA XA mình = TIẾN.")
    inv = list(cfg.MOTOR_INVERT)
    wrong = []
    try:
        for i, name in enumerate(WHEELS):
            input(f"\n>> Nhấn Enter để thử bánh {name} ...")
            rpms = []

            def f(t, i=i):
                d = [0.0] * 4
                d[i] = duty
                link.send_open_loop(d)
                if t > 1.0:
                    rpms.append(link.telemetry.rpm[i])
            hold(link, 2.0, f)
            _brake(link)
            avg = sum(rpms) / max(1, len(rpms))
            others = [abs(x) for k, x in enumerate(link.telemetry.rpm) if k != i]
            print(f"   {name}: tốc độ đo trung bình {avg:+.1f} RPM")
            if abs(avg) < 3:
                print("   !! Không đo được tốc độ: kiểm tra dây encoder (VCC 5V, GND, kênh A) và chân Arduino")
            if not _yes_no("   Bánh có quay theo chiều TIẾN không? [c/k]: "):
                inv[i] = not inv[i]
                wrong.append(name)
            if max(others, default=0) > 3:
                print("   !! Bánh khác cũng báo tốc độ -> có thể đấu nhầm encoder giữa các bánh")
            time.sleep(0.3)
    finally:
        _brake(link)
    print("\n" + "=" * 70)
    if wrong:
        print(f" Bánh quay NGƯỢC: {', '.join(wrong)}")
        print(f" Sửa robot/config.py:  MOTOR_INVERT = {tuple(inv)}")
        print(" rồi nạp lại Arduino (python flash_arduino.py). KHÔNG cần đổi dây đỏ/trắng.")
    else:
        print(f" Cả 4 bánh quay ĐÚNG chiều TIẾN – giữ MOTOR_INVERT = {tuple(cfg.MOTOR_INVERT)}")
    print("=" * 70)


def cmd_live(link, args):
    """Không quay động cơ: cộng dồn số vòng đo được của cả 4 bánh, in mỗi `every` giây kèm trạng thái nguồn Pi.
    Quay tay lần lượt từng bánh, rồi lay nhẹ từng bó dây encoder: bánh nào số vòng đứng yên khi quay
    (hoặc tụt khi lay dây) là encoder bánh đó mất nguồn / tiếp xúc kém."""
    print(f"Trong {args.seconds:.0f} s: quay TAY lần lượt FL, FR, RL, RR mỗi bánh ~1 vòng (công tắc động cơ OFF).")
    print("Cột = số vòng cộng dồn (tốc độ RPM lúc in). Bánh đang quay mà số vòng đứng yên -> encoder bánh đó không có xung.")
    print("Ctrl+C để dừng sớm.")
    revs = [0.0] * 4
    t0 = last = time.monotonic()
    next_print = t0 + args.every
    try:
        while True:
            now = time.monotonic()
            rpm = list(link.telemetry.rpm)
            for i in range(4):
                revs[i] += abs(rpm[i]) / 60.0 * (now - last)
            last = now
            if now >= next_print or now - t0 >= args.seconds:
                cols = "  ".join(f"{WHEELS[i]} {revs[i]:5.2f} ({rpm[i]:+5.1f})" for i in range(4))
                print(f"{now - t0:5.1f}s  {cols}  | nguồn Pi: {pi_power_state()}", flush=True)
                next_print += args.every
            if now - t0 >= args.seconds:
                break
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("Dừng sớm.")
    print("KẾT QUẢ (mỗi bánh quay ~1 vòng thì phải ra 0,8–1,2):")
    for i in range(4):
        verdict = "CÓ xung" if revs[i] >= 0.3 else "KHÔNG có xung (hoặc chưa quay bánh này)"
        print(f"  {WHEELS[i]}: {revs[i]:.2f} vòng -> {verdict}")


# Chân điều khiển từng bánh (giống firmware: PIN_EN, PIN_IN1, PIN_IN2) – dùng để chỉ đúng dây cần đo
_EN_PATH = ("D5 → ENA L298N số 1", "D6 → ENB L298N số 1", "D9 → ENA L298N số 2", "D10 → ENB L298N số 2")
_IN1_PATH = ("D4 → IN1 L298N số 1", "D8 → IN3 L298N số 1", "D12 → IN1 L298N số 2", "A0 → IN3 L298N số 2")
_IN2_PATH = ("D7 → IN2 L298N số 1", "D11 → IN4 L298N số 1", "D13 → IN2 L298N số 2", "A1 → IN4 L298N số 2")
_OUT_PATH = ("OUT1/OUT2 L298N số 1", "OUT3/OUT4 L298N số 1", "OUT1/OUT2 L298N số 2", "OUT3/OUT4 L298N số 2")


def _dir_path(i: int, sign: float) -> str:
    """Dây chiều được kéo lên 5 V khi bánh i chạy theo dấu `sign` (+ = tiến) – theo MOTOR_INVERT đã nạp."""
    u = sign * (-1.0 if cfg.MOTOR_INVERT[i] else 1.0)
    return _IN1_PATH[i] if u > 0 else _IN2_PATH[i]


def _split_path(path: str):
    """'A0 → IN3 L298N số 2' -> ('A0', 'IN3', 'L298N số 2')."""
    pin, dst = path.split(" → ")
    name, board = dst.split(" ", 1)
    return pin, name, board


def _pwm_of(duty: float) -> int:
    """Giá trị PWM (0..255) firmware đưa ra chân EN với mức ga `duty` (giống setMotor())."""
    a, dz, lin = abs(duty), float(cfg.PWM_DEADZONE), 0.03
    if a < 0.002:
        return 0
    f = a / lin * (dz + (255.0 - dz) * lin) if a < lin else dz + (255.0 - dz) * a
    return min(255, int(f + 0.5))


def _measure_guide(i: int, sign: float, duty: float) -> str:
    """Hướng dẫn đo điện áp TRONG LÚC bánh i đang chạy (đồng hồ thang V DC)."""
    _, en, board = _split_path(_EN_PATH[i])
    hi = _split_path(_dir_path(i, sign))[1]
    lo = _split_path(_dir_path(i, -sign))[1]
    k = _pwm_of(duty) / 255.0
    o1, o2 = _OUT_PATH[i].split(" ", 1)[0].split("/")
    return (f"   ĐO NGAY (thang V DC, que ĐEN giữ ở vít GND của {board}, que ĐỎ chạm lần lượt):\n"
            f"      chân {en} ≈ {5.0 * k:.1f} V   |   chân {hi} ≈ 5 V   |   chân {lo} ≈ 0 V\n"
            f"      rồi que ĐỎ vít {o1}, que ĐEN vít {o2}: ≈ {k * 10.0:.0f} V trở lên (đổi dấu khi chạy chiều kia)")


def _swap_fix(pa: str, pb: str) -> str:
    """Câu sửa khi 2 dây chiều pa, pb (dạng 'D13 → IN2 L298N số 2') bị tráo chỗ."""
    a_pin, a_in, a_board = _split_path(pa)
    b_pin, b_in, b_board = _split_path(pb)
    where = (f"{a_in} và {b_in} của {a_board}" if a_board == b_board else f"{a_in} {a_board} và {b_in} {b_board}")
    return (f"2 dây {a_pin} và {b_pin} đang cắm TRÁO CHỖ nhau ({a_pin} phải vào {a_in}, {b_pin} phải vào {b_in}).\n"
            f"      SỬA: tắt công tắc động cơ, rút 2 đầu dây đang cắm ở chân {where}, ĐỔI CHỖ cho nhau "
            f"(không cần hàn), rồi chạy lại lệnh này.")


def _enc_verdict(rpm: float, driven: bool) -> str:
    a = abs(rpm)
    if driven:
        if a < 3:
            return "KHÔNG có xung (nếu bánh có quay: encoder mất nguồn / dây vàng hở)"
        if a > 150:
            return "XUNG GIẢ (quá nhanh – encoder nhiễu / thiếu nguồn)"
        return "ĐẠT"
    return "ĐẠT (đứng yên)" if a < 3 else "SAI: bánh không chạy mà báo tốc độ (nhiễu / đấu chéo)"


def cmd_enc(link, args):
    """CẤP ĐIỆN động cơ, robot kê lên: lần lượt chạy VÒNG HỞ từng bánh (duty cố định) rồi đọc tốc độ encoder
    của cả 4 bánh. Suốt bài luôn gửi lệnh vòng hở (bánh không thử = duty 0) -> bánh có encoder nhiễu KHÔNG tự
    quay theo bộ điều khiển. Kết thúc: phanh khẩn E,1 (tự xóa khi mở cổng lần sau vì Arduino khởi động lại)."""
    import threading
    duty = max(0.1, min(0.6, args.duty))
    duty_all = max(0.0, min(0.6, args.duty_all))
    both = bool(getattr(args, "both", False))
    guide = bool(getattr(args, "measure", False))
    only = getattr(args, "only", None)
    wheels = list(range(4))
    if only:
        names = [w.strip().upper() for w in only.split(",") if w.strip()]
        bad = [w for w in names if w not in WHEELS]
        if bad:
            print(f"--only: không có bánh {', '.join(bad)} (chỉ có {', '.join(WHEELS)})")
            return
        wheels = [WHEELS.index(w) for w in names]
    cur = [0.0] * 4
    stop_ev = threading.Event()

    def keep_alive():
        while not stop_ev.is_set():
            link.send_open_loop(list(cur))
            time.sleep(0.04)

    def measure(seconds):
        samples = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            if time.monotonic() - t0 > 0.8:                 # bỏ 0,8 s đầu (đang tăng tốc)
                samples.append(list(link.telemetry.rpm))
            time.sleep(0.04)
        if not samples:
            return [0.0] * 4
        return [sum(s[k] for s in samples) / len(samples) for k in range(4)]

    th = threading.Thread(target=keep_alive, daemon=True)
    th.start()
    pm = PiPowerMonitor()
    rows = []
    pairs = []
    all_avg = None
    try:
        print("Robot phải KÊ LÊN, 4 bánh không chạm sàn. Tay đặt sẵn ở công tắc động cơ.")
        input(f">> BẬT công tắc động cơ bây giờ rồi nhấn Enter (mỗi bánh chạy duty {duty:.0%} trong {args.seconds:.0f} s)...")
        pm.start()
        print("(Nhìn từng lượt: bánh nào quay thật, quay TIẾN hay LÙI)")
        still = measure(1.5)
        print("Đứng yên (duty 0):  " + "  ".join(f"{WHEELS[k]} {still[k]:+6.1f}" for k in range(4)) + " RPM")
        for k in range(4):
            if abs(still[k]) >= 3:
                print(f"  !! {WHEELS[k]} báo tốc độ khi đứng yên -> encoder nhiễu")
        for i in wheels:
            avgs = []
            for sign in ((1.0, -1.0) if both else (1.0,)):
                label = "" if not both else (" TIẾN" if sign > 0 else " LÙI")
                print(f"-> Chạy bánh {WHEELS[i]}{label} ...", flush=True)
                if guide:
                    print(_measure_guide(i, sign, duty), flush=True)
                pm.stage = WHEELS[i]
                cur[:] = [sign * duty if k == i else 0.0 for k in range(4)]
                avg = measure(args.seconds)
                cur[:] = [0.0] * 4
                pm.stage = "nghỉ"
                avgs.append(avg)
                print("   tốc độ đo:  " + "  ".join(f"{WHEELS[k]} {avg[k]:+6.1f}" for k in range(4)) + " RPM")
                time.sleep(1.0)                              # chờ bánh dừng hẳn
            rows.append((i, avgs[0], avgs[1] if both else None))
        # Bánh chỉ quay 1 chiều: thử CHẠY CÙNG LÚC từng cặp ở chiều hỏng. Cả 2 cùng quay -> 2 dây chiều đó TRÁO CHỖ
        # (mỗi dây đang kéo chân IN của bánh kia); vẫn đứng im -> dây hở thật.
        one_dir = [(i, 1.0 if abs(rev[i]) >= 3 else -1.0) for i, avg, rev in rows
                   if rev is not None and (abs(avg[i]) >= 3) != (abs(rev[i]) >= 3)]
        for x in range(len(one_dir)):
            for y in range(x + 1, len(one_dir)):
                (a, sa), (b, sb) = one_dir[x], one_dir[y]
                print(f"-> Thử CHẠY CÙNG LÚC {WHEELS[a]} {'TIẾN' if sa > 0 else 'LÙI'} + "
                      f"{WHEELS[b]} {'TIẾN' if sb > 0 else 'LÙI'} (tìm dây tráo chỗ) ...", flush=True)
                pm.stage = "CẶP"
                cur[:] = [sa * duty if k == a else sb * duty if k == b else 0.0 for k in range(4)]
                pavg = measure(args.seconds)
                cur[:] = [0.0] * 4
                pm.stage = "nghỉ"
                print("   tốc độ đo:  " + "  ".join(f"{WHEELS[k]} {pavg[k]:+6.1f}" for k in range(4)) + " RPM")
                pairs.append((a, sa, b, sb, pavg))
                time.sleep(1.0)
        if duty_all > 0:
            print(f"-> Chạy CẢ 4 BÁNH cùng lúc (duty {duty_all:.0%}) – thử nguồn khi tải nặng nhất ...", flush=True)
            pm.stage = "CẢ 4 BÁNH"
            cur[:] = [duty_all] * 4
            all_avg = measure(args.seconds)
            cur[:] = [0.0] * 4
            pm.stage = "nghỉ"
            print("   tốc độ đo:  " + "  ".join(f"{WHEELS[k]} {all_avg[k]:+6.1f}" for k in range(4)) + " RPM")
            time.sleep(1.0)
    finally:
        cur[:] = [0.0] * 4
        stop_ev.set()
        th.join()
        pm.stop()
        link.estop(True)                                     # phanh giữ cả 4 bánh
        time.sleep(0.1)
    swapped = {}
    for a, sa, b, sb, pavg in pairs:
        if abs(pavg[a]) >= 3 and abs(pavg[b]) >= 3 and a not in swapped and b not in swapped:
            swapped[a] = swapped[b] = (a, sa, b, sb)
    print("\nKẾT QUẢ (bánh đang chạy phải có tốc độ hợp lý, 3 bánh còn lại ~0):")
    for i, avg, rev in rows:
        others = [WHEELS[k] for k in range(4) if k != i and (abs(avg[k]) >= 3 or (rev is not None and abs(rev[k]) >= 3))]
        if rev is None:
            line = f"  {WHEELS[i]}: {avg[i]:+6.1f} RPM -> {_enc_verdict(avg[i], True)}"
        else:
            line = (f"  {WHEELS[i]}: TIẾN {abs(avg[i]):5.1f} RPM -> {_enc_verdict(avg[i], True).split(' (')[0]}"
                    f"  |  LÙI {abs(rev[i]):5.1f} RPM -> {_enc_verdict(rev[i], True).split(' (')[0]}")
        if others:
            line += f" | bánh khác cũng báo tốc độ: {', '.join(others)} (nhiễu / đấu chéo encoder)"
        print(line)
        if rev is not None:
            f_ok, r_ok = abs(avg[i]) >= 3, abs(rev[i]) >= 3
            if i in swapped:
                a, sa, b, sb = swapped[i]
                print(f"      -> chiều {'TIẾN' if (sa if i == a else sb) > 0 else 'LÙI'} chỉ quay khi chạy CÙNG LÚC với "
                      f"{WHEELS[b if i == a else a]} -> TRÁO DÂY (xem KẾT LUẬN bên dưới)")
            elif f_ok and not r_ok:
                print(f"      -> chỉ hỏng chiều LÙI: đo dây {_dir_path(i, -1.0)} (tắt nguồn, thang bíp – phải BÍP)")
            elif r_ok and not f_ok:
                print(f"      -> chỉ hỏng chiều TIẾN: đo dây {_dir_path(i, 1.0)} (tắt nguồn, thang bíp – phải BÍP)")
            elif not f_ok and not r_ok:
                print(f"      -> hỏng CẢ 2 chiều: đo dây {_EN_PATH[i]}, vít {_OUT_PATH[i]} + giắc động cơ, "
                      f"nguồn 12 V / GND của L298N; rồi 2 dây {_IN1_PATH[i]} và {_IN2_PATH[i]}")
    done = set()
    for a, sa, b, sb, pavg in pairs:
        pa, pb = _dir_path(a, sa), _dir_path(b, sb)
        if swapped.get(a) == (a, sa, b, sb) and (a, b) not in done:
            done.add((a, b))
            print(f"  KẾT LUẬN {WHEELS[a]} + {WHEELS[b]}: chạy riêng thì đứng im, chạy CÙNG LÚC thì CẢ 2 quay -> "
                  + _swap_fix(pa, pb))
        elif abs(pavg[a]) < 3 and abs(pavg[b]) < 3:
            print(f"  {WHEELS[a]} + {WHEELS[b]} chạy cùng lúc vẫn đứng im -> KHÔNG phải tráo dây giữa 2 bánh này: "
                  f"dây {pa} và {pb} HỞ – đo bíp từng dây")
    if all_avg is not None:
        weak = [WHEELS[k] for k in range(4) if abs(all_avg[k]) < 3]
        print(f"  CẢ 4 BÁNH: " + "  ".join(f"{WHEELS[k]} {all_avg[k]:+.1f}" for k in range(4)) + " RPM -> "
              + ("cả 4 encoder có xung" if not weak else f"KHÔNG có xung ở: {', '.join(weak)}"))
    pm.report(["đứng yên"] + [WHEELS[i] for i in wheels] + ["CẶP", "CẢ 4 BÁNH"])
    print("Đã PHANH 4 bánh. TẮT công tắc động cơ. Nhìn lại: bánh nào KHÔNG quay khi tới lượt -> kiểm tra dây động cơ / L298N.")


def _ask_volts(prompt: str):
    """Hỏi 1 số đo (V). Chấp nhận '1,9' / '1.9V'. 'q' = dừng (trả None)."""
    while True:
        try:
            raw = input(prompt).strip().lower().replace(",", ".").rstrip("v").strip()
        except EOFError:
            return None
        if raw in ("q", "quit", "thoat"):
            return None
        try:
            return float(raw)
        except ValueError:
            print("      (nhập 1 con số, vd 1.9 hoặc 0 hoặc 5 – gõ q để dừng)")


def _pin_hint(pin: str) -> str:
    on_board = pin[1:] if pin.startswith("D") else pin
    side = "hàng chân số 0–13 (cạnh trên)" if pin.startswith("D") else "hàng chân A0–A5 (cạnh dưới)"
    warn = " – CẨN THẬN: chân 13 nằm SÁT chân GND, không để que chạm 2 chân" if pin == "D13" else ""
    return f"mối hàn chân in số {on_board} trên Arduino, {side}{warn}"


def cmd_fix(link, args):
    """HƯỚNG DẪN SỬA 1 BÁNH KHÔNG QUAY (robot kê lên): giữ bánh đó chạy liên tục ở chiều hỏng, hỏi lần lượt từng
    số đo đồng hồ (thang V DC) ở chân L298N / Arduino rồi KẾT LUẬN đúng chỗ hỏng và cách sửa."""
    import threading
    name = args.wheel.strip().upper()
    if name not in WHEELS:
        print(f"Không có bánh {name} (chỉ có {', '.join(WHEELS)})")
        return
    i = WHEELS.index(name)
    sign = -1.0 if args.rev else 1.0
    duty = max(0.1, min(0.6, args.duty))
    dname = "LÙI" if args.rev else "TIẾN"
    en_pin, en, board = _split_path(_EN_PATH[i])
    hi_pin, hi, _ = _split_path(_dir_path(i, sign))
    lo_pin, lo, _ = _split_path(_dir_path(i, -sign))
    o1, o2 = _OUT_PATH[i].split(" ", 1)[0].split("/")
    k = _pwm_of(duty) / 255.0
    cur = [sign * duty if j == i else 0.0 for j in range(4)]
    stop_ev = threading.Event()
    t_end = time.monotonic() + 60.0 * args.minutes

    def keep_alive():
        while not stop_ev.is_set() and time.monotonic() < t_end:
            link.send_open_loop(list(cur))
            time.sleep(0.04)
        link.send_open_loop([0.0] * 4)

    def rpm_now():
        return abs(link.telemetry.rpm[i])

    def conclude(msg):
        print("\n" + "=" * 70 + f"\n KẾT LUẬN bánh {name} ({dname}): " + msg + "\n" + "=" * 70)

    print(f"SỬA BÁNH {name} – chiều {dname}. Robot KÊ LÊN, tay xa bánh xe. Đồng hồ để thang V DC (20 V).")
    print(f"Suốt bài, bánh {name} được lệnh chạy {dname} liên tục (tối đa {args.minutes:g} phút). Gõ q để dừng.")
    print(f"QUE ĐEN: kẹp/giữ cố định ở vít GND của {board} (vít giữa cụm 3 vít nguồn) cho mọi phép đo dưới đây.")
    print(f"Hàng chân điều khiển trên L298N có in chữ: ENA · IN1 · IN2 · IN3 · IN4 · ENB")
    input(">> BẬT công tắc động cơ rồi nhấn Enter...")
    th = threading.Thread(target=keep_alive, daemon=True)
    th.start()
    try:
        time.sleep(1.5)
        if rpm_now() >= 3:
            conclude(f"bánh đang QUAY bình thường ({rpm_now():.0f} RPM) -> lỗi CHẬP CHỜN do tiếp xúc lỏng. "
                     f"Cắm chặt lại dây {en_pin} → {en}, {hi_pin} → {hi}, {lo_pin} → {lo} và 2 vít {o1}/{o2}, "
                     f"rồi chạy lại 'enc --both'.")
            return
        print(f"\n[Bánh {name} đang được lệnh chạy {dname} mà đứng im – bắt đầu đo]")

        def loose_check(where):
            if rpm_now() >= 3:
                conclude(f"bánh vừa QUAY khi anh chạm que ở {where} -> TIẾP XÚC LỎNG đúng chỗ đó: cắm chặt / thay dây.")
                return True
            return False

        v = _ask_volts(f"  1) Que ĐỎ chạm chân {en} của {board}. Đồng hồ hiện bao nhiêu V? (đúng ≈ {5 * k:.1f}): ")
        if v is None or loose_check(f"chân {en}"):
            return
        if v < 0.5:
            v2 = _ask_volts(f"     -> Thấp. Que ĐỎ chạm {_pin_hint(en_pin)}. Bao nhiêu V? (đúng ≈ {5 * k:.1f}): ")
            if v2 is None:
                return
            if v2 >= 0.5:
                conclude(f"Arduino CÓ ra tín hiệu ở chân {en_pin} mà chân {en} không có -> DÂY {en_pin} → {en} đứt hoặc "
                         f"cắm nhầm sang chân 5V bên cạnh (cặp chân jumper cũ). SỬA: tắt nguồn, thay sợi dây mới, "
                         f"cắm ĐÚNG chân có in chữ {en}.")
            else:
                conclude(f"chân {en_pin} của Arduino KHÔNG ra tín hiệu -> mối hàn chân {en_pin} hở / chạm chân bên cạnh. "
                         f"SỬA: rút USB, tháo chip, soi mối hàn chân {en_pin}, hút thiếc chỗ dính sang chân bên cạnh, hàn lại.")
            return
        hint13 = "  (Mẹo: lúc này đèn L trên Arduino phải SÁNG)" if hi_pin == "D13" else ""
        print(f"     OK – chân {en} có tín hiệu.{hint13}")
        v = _ask_volts(f"  2) Que ĐỎ chạm chân {hi} của {board}. Bao nhiêu V? (đúng ≈ 5): ")
        if v is None or loose_check(f"chân {hi}"):
            return
        if v < 3.0:
            v2 = _ask_volts(f"     -> Thấp. Que ĐỎ chạm {_pin_hint(hi_pin)}. Bao nhiêu V? (đúng ≈ 5): ")
            if v2 is None:
                return
            if v2 >= 3.0:
                conclude(f"Arduino CÓ ra 5 V ở chân {hi_pin} mà chân {hi} không có -> DÂY {hi_pin} → {hi} đứt hoặc cắm "
                         f"nhầm chân. SỬA: tắt nguồn, thay sợi dây mới, cắm ĐÚNG chân có in chữ {hi}.")
            else:
                conclude(f"chân {hi_pin} của Arduino KHÔNG lên 5 V -> mối hàn chân {hi_pin} chạm GND / chân bên cạnh "
                         f"hoặc hở. SỬA: rút USB, tháo chip, soi mối hàn chân {hi_pin}, hút thiếc chỗ dính, hàn lại.")
            return
        print(f"     OK – chân {hi} có 5 V.")
        v = _ask_volts(f"  3) Que ĐỎ chạm chân {lo} của {board}. Bao nhiêu V? (đúng ≈ 0): ")
        if v is None or loose_check(f"chân {lo}"):
            return
        if v > 1.0:
            conclude(f"chân {lo} đang có điện (phải 0 V) -> dây {lo_pin} → {lo} cắm nhầm / chạm chân bên cạnh, hoặc 2 dây "
                     f"IN đang tráo chỗ. SỬA: tắt nguồn, rút ra cắm lại đúng: {hi_pin} → {hi}, {lo_pin} → {lo}.")
            return
        print(f"     OK – chân {lo} ≈ 0 V. Tín hiệu điều khiển vào L298N ĐÃ ĐÚNG.")
        v = _ask_volts(f"  4) Que ĐỎ chạm vít {o1}, que ĐEN chuyển sang vít {o2}. Bao nhiêu V? (đúng ≈ {k * 10:.0f} trở lên): ")
        if v is None or loose_check(f"vít {o1}/{o2}"):
            return
        if abs(v) < 1.5:
            conclude(f"tín hiệu vào {board} đã đúng ({en}, {hi}, {lo}) mà {o1}/{o2} KHÔNG ra điện -> kênh này của "
                     f"{board} HỎNG (IC L298 / mạch). SỬA: thay module {board} (giữ nguyên thứ tự dây).")
        else:
            conclude(f"{board} ĐÃ ra điện ở {o1}/{o2} ({v:.1f} V) mà bánh đứng im -> đường từ vít {o1}/{o2} tới động cơ "
                     f"bị HỞ. SỬA: tắt nguồn, siết lại 2 vít (vít phải kẹp vào lõi đồng, không kẹp vỏ nhựa), cắm chặt "
                     f"giắc 6 chân ở đuôi động cơ {name}; rút 2 dây khỏi vít đo điện trở 2 dây đó phải 2–10 Ω "
                     f"(OL = dây / động cơ đứt).")
    finally:
        cur[:] = [0.0] * 4
        stop_ev.set()
        th.join()
        link.estop(True)
        time.sleep(0.1)
        print("Đã PHANH. TẮT công tắc động cơ.")


def cmd_count(link, args):
    print(f"Quay TAY bánh {WHEELS[args.wheel]} đúng {args.turns} vòng (chậm, đều), xong nhấn Enter.")
    print("(không cấp điện động cơ cũng được, chỉ cần Arduino + encoder có điện)")
    revs = [0.0]
    last = [time.monotonic()]
    import threading
    done = threading.Event()

    def integ():
        while not done.is_set():
            now = time.monotonic()
            revs[0] += abs(link.telemetry.rpm[args.wheel]) / 60.0 * (now - last[0])
            last[0] = now
            time.sleep(0.01)
    th = threading.Thread(target=integ, daemon=True)
    th.start()
    input(">> Bắt đầu quay, Enter khi xong...")
    done.set()
    th.join()
    measured = revs[0]
    print(f"Đo được {measured:.2f} vòng (cấu hình GEAR_RATIO = {cfg.GEAR_RATIO})")
    if measured > 0.1:
        ratio = cfg.GEAR_RATIO * measured / args.turns
        print(f"-> GEAR_RATIO thực tế ≈ {ratio:.1f}  (sai lệch {100 * (measured / args.turns - 1):+.1f}%)")


def cmd_pattern(link, args):
    kin = MecanumKinematics.from_config(cfg)
    v, w = args.speed, 0.6
    moves = [("TIẾN", (v, 0, 0)), ("LÙI", (-v, 0, 0)), ("SANG TRÁI", (0, v, 0)),
             ("SANG PHẢI", (0, -v, 0)), ("QUAY TRÁI", (0, 0, w)), ("QUAY PHẢI", (0, 0, -w))]
    input("Đặt robot trên sàn, xung quanh trống 1 m. Enter để bắt đầu...")
    for name, (vx, vy, wz) in moves:
        print(f"  -> {name}")
        rpm = kin.inverse(vx, vy, wz)
        hold(link, 1.5, lambda t: link.send_wheels(rpm))
        hold(link, 0.8, lambda t: link.stop())
    print("Nếu SANG TRÁI/PHẢI bị chạy chéo hoặc xoay -> con lăn mecanum lắp sai (phải thành hình chữ X nhìn từ trên).")


def _wrap180(d: float) -> float:
    return (d + 180.0) % 360.0 - 180.0


def _load_flag(ratio: float, sat: float) -> str:
    """Đánh giá 1 bánh trong bài load: '' (tốt) / 'MẤT KIỂM SOÁT' (ga bão hòa mà quay QUÁ nhanh -> encoder chéo/nhiễu)
    / 'THIẾU LỰC' (ga bão hòa hoặc không đạt 80 % tốc độ đặt)."""
    if sat > 30.0 and ratio > 1.5:
        return "MẤT KIỂM SOÁT"
    if sat > 30.0 or ratio < 0.8:
        return "THIẾU LỰC"
    return ""


def cmd_load(link, args):
    """CHẠY THỬ CÓ TẢI trên sàn (vd chở 25 kg): TIẾN, LÙI, SANG TRÁI, SANG PHẢI ở vòng kín.
    Mỗi lượt đo: tốc độ đặt / đo 4 bánh, mức ga u (|u| ~ 1 = động cơ hết lực), góc lệch hướng (la bàn), nguồn Pi.
    An toàn: tự PHANH nếu robot xoay quá --max-turn độ (bánh quay sai chiều / con lăn lắp sai) hoặc Ctrl+C."""
    kin = MecanumKinematics.from_config(cfg)
    v = max(0.05, min(0.35, args.speed))
    moves = [("TIẾN", (v, 0.0, 0.0)), ("LÙI", (-v, 0.0, 0.0)), ("SANG TRÁI", (0.0, v, 0.0)), ("SANG PHẢI", (0.0, -v, 0.0))]
    print(f"CHẠY THỬ CÓ TẢI {args.load:g} kg – tốc độ {v:.2f} m/s, mỗi hướng {args.seconds:.1f} s "
          f"(đi ~{v * args.seconds * 100:.0f} cm rồi chạy ngược về).")
    print("Robot đặt TRÊN SÀN, tải buộc chắc, xung quanh trống ≥ 1,5 m. Tay đặt sẵn ở công tắc / nút dừng khẩn.")
    print(f"Robot tự PHANH nếu xoay quá {args.max_turn:g}°. Ctrl+C bất cứ lúc nào = PHANH.")
    input(">> BẬT công tắc động cơ rồi nhấn Enter để bắt đầu...")
    pm = PiPowerMonitor().start()
    results, aborted = [], None
    try:
        hold(link, 1.0, lambda t: link.stop())
        for name, (vx, vy, wz) in moves:
            tgt = kin.inverse(vx, vy, wz)
            print(f"-> {name:9s} đặt: " + "  ".join(f"{WHEELS[k]} {tgt[k]:+5.1f}" for k in range(4)) + " RPM", flush=True)
            pm.stage = name
            tel = link.telemetry
            yaw0 = tel.yaw if tel.yaw_ok else None
            samples, turn = [], 0.0
            runaway = [0] * 4
            t0 = time.monotonic()
            while time.monotonic() - t0 < args.seconds:
                link.send_wheels(tgt)
                tel = link.telemetry
                if time.monotonic() - t0 > 0.7:             # bỏ 0,7 s đầu (đang tăng tốc)
                    samples.append((list(tel.rpm), list(tel.u)))
                    for k in range(4):                     # ga 100 % mà vẫn quay QUÁ nhanh -> mất kiểm soát
                        bad = abs(tel.u[k]) >= 0.95 and abs(tel.rpm[k]) > 1.6 * abs(tgt[k]) + 10.0
                        runaway[k] = runaway[k] + 1 if bad else 0
                    k = max(range(4), key=lambda j: runaway[j])
                    if runaway[k] >= 15:                   # ~0,6 s liên tục
                        aborted = (f"{name}: bánh {WHEELS[k]} MẤT KIỂM SOÁT (ga 100 % mà tốc độ đo gấp "
                                   f"{abs(tel.rpm[k]) / max(abs(tgt[k]), 1e-3):.1f} lần tốc độ đặt) -> encoder ĐẤU CHÉO "
                                   "giữa các bánh / nhiễu")
                        break
                if yaw0 is not None and tel.yaw_ok:
                    turn = _wrap180(tel.yaw - yaw0)
                    if abs(turn) > args.max_turn:
                        aborted = (f"{name}: robot XOAY {turn:+.0f}° (quá {args.max_turn:g}°) -> có bánh quay SAI CHIỀU "
                                   "hoặc con lăn mecanum lắp sai")
                        break
                if tel.estop:
                    aborted = "Arduino báo DỪNG KHẨN (nút dừng khẩn / lệnh E)"
                    break
                time.sleep(0.04)
            pm.stage = "nghỉ"
            hold(link, 1.2, lambda t: link.stop())
            results.append((name, tgt, samples, turn if yaw0 is not None else None))
            if aborted:
                break
    finally:
        link.stop()
        pm.stop()
        link.estop(True)                                     # phanh giữ cả 4 bánh
        time.sleep(0.1)

    print(f"\nKẾT QUẢ CHẠY CÓ TẢI {args.load:g} kg ở {v:.2f} m/s")
    print("  (đo = tốc độ thực / tốc độ đặt; ga = mức điều khiển trung bình, 100 % = hết lực; bão hòa = % thời gian ga ≥ 95 %)")
    weak, drift, lost = [], [], []
    for name, tgt, samples, turn in results:
        if not samples:
            print(f"  {name}: không đủ số liệu (dừng sớm)")
            continue
        parts = []
        for k in range(4):
            meas = sum(abs(sm[0][k]) for sm in samples) / len(samples)
            ga = sum(abs(sm[1][k]) for sm in samples) / len(samples)
            sat = 100.0 * sum(1 for sm in samples if abs(sm[1][k]) >= 0.95) / len(samples)
            ratio = meas / abs(tgt[k]) if abs(tgt[k]) > 1e-3 else 1.0
            flag = _load_flag(ratio, sat)
            if flag == "MẤT KIỂM SOÁT":
                lost.append(f"{name}/{WHEELS[k]}")
            elif flag:
                weak.append(f"{name}/{WHEELS[k]}")
            flag = f" {flag}" if flag else ""
            parts.append(f"      {WHEELS[k]}: đo {100 * ratio:3.0f}%   ga {100 * ga:3.0f}%   bão hòa {sat:3.0f}%{flag}")
        hd = "" if turn is None else f"  (lệch hướng {turn:+.1f}°)"
        print(f"  {name}{hd}")
        print("\n".join(parts))
        if turn is not None and abs(turn) > (10.0 if name in ("TIẾN", "LÙI") else 15.0):
            drift.append(f"{name} {turn:+.0f}°")
    print()
    if aborted:
        print(f"  !! DỪNG SỚM: {aborted}. Chạy lại 'enc' (kê robot) để xem bánh nào quay sai chiều.")
    if lost:
        print(f"  -> MẤT KIỂM SOÁT ở: {', '.join(lost)}. Bộ điều khiển đọc NHẦM encoder của bánh khác (dây vàng / dây động cơ "
              "đấu chéo) nên đẩy hết ga. Mọi đánh giá lực ở lần chạy này KHÔNG có giá trị – sửa đấu chéo rồi chạy lại.")
    elif weak:
        print(f"  -> THIẾU LỰC ở: {', '.join(weak)}. Động cơ / L298N không kéo nổi {args.load:g} kg ở {v:.2f} m/s: "
              "giảm tốc độ (--speed nhỏ hơn) hoặc giảm tải; kiểm tra nguồn 12 V có bị sụt khi chạy không.")
    if results and not aborted and not weak and not lost:
        print(f"  -> ĐỦ LỰC: cả 4 bánh bám tốc độ đặt khi chở {args.load:g} kg ở {v:.2f} m/s.")
    if drift:
        print(f"  -> Lệch hướng nhiều: {', '.join(drift)} (bài này chưa bật giữ hướng bằng la bàn; chương trình chính sẽ tự bù). "
              "Lệch lớn ở SANG TRÁI/PHẢI: kiểm tra con lăn hình chữ X và tải đặt lệch tâm.")
    pm.report(["đứng yên"] + [m[0] for m in moves])
    print("Đã PHANH 4 bánh. TẮT công tắc động cơ. Sờ thử tản nhiệt 2 L298N: nóng quá không giữ tay được -> giảm tải / tốc độ.")


def _ask_cm(prompt: str):
    """Hỏi 1 số đo bằng cm (chấp nhận dấu phẩy, 'm' -> đổi ra cm). Enter trống = bỏ qua (None)."""
    while True:
        try:
            s = input(prompt).strip().lower().replace(",", ".").replace("cm", "").strip()
        except EOFError:
            return None
        if not s or s == "q":
            return None
        try:
            if s.endswith("m"):
                return float(s[:-1]) * 100.0
            v = float(s)
            return v * 100.0 if v < 3.0 else v          # gõ 0.97 (mét) hay 97 (cm) đều được
        except ValueError:
            print("      (nhập 1 con số, vd 97 hoặc 97,5 – Enter trống để bỏ qua)")


def cmd_di(link, args):
    """ĐO HỆ SỐ QUÃNG ĐƯỜNG (có tải, trên sàn): đi thẳng --dai mét theo encoder rồi PHANH, người đo bằng thước.
    Hệ số = thật / encoder -> hieu_chinh.json; main.py dùng để đi nốt đoạn cuối khi trụ đã khuất camera."""
    note = apply_file(cfg, PROJECT_DIR)
    if note:
        print(note)
    kin = MecanumKinematics.from_config(cfg)
    k_old = float(getattr(cfg, "ODOM_SCALE", 1.0))
    dist = max(0.3, min(3.0, args.dai))
    v = max(0.04, min(0.2, args.speed))
    print(f"ĐO QUÃNG ĐƯỜNG: robot đi THẲNG {dist:.2f} m theo encoder (tốc độ {v:.2f} m/s, hệ số hiện tại {k_old:.3f}) rồi phanh.")
    print("Chuẩn bị: chở ĐÚNG tải sẽ chạy (vd 15 kg), sàn khô, phía trước trống ≥ " + f"{dist + 0.5:.1f} m.")
    print("  1) Dán băng dính đánh dấu sàn ngay MÉP TRƯỚC bánh trước (hoặc đặt mép trước bánh đúng 1 đường ron gạch).")
    print("  2) Sau khi robot dừng: đo từ vạch đánh dấu tới MÉP TRƯỚC bánh trước (cùng bánh đó) bằng thước, đơn vị cm.")
    print("Ctrl+C bất cứ lúc nào = PHANH.")
    input(">> BẬT công tắc động cơ rồi nhấn Enter để chạy...")
    raw, side, th = 0.0, 0.0, 0.0
    aborted = None
    try:
        hold(link, 0.8, lambda t: link.stop())
        t_last = time.monotonic()
        t0 = t_last
        t_max = dist / v * 2.5 + 3.0
        while True:
            now = time.monotonic()
            dt, t_last = min(0.2, now - t_last), now
            tel = link.telemetry
            mvx, mvy, mwz = kin.forward(tel.rpm)
            raw += mvx * dt
            side += mvy * dt
            th += mwz * dt
            left = dist - raw * k_old
            if left <= 0.003:
                break
            if tel.estop:
                aborted = "Arduino báo DỪNG KHẨN"
                break
            if now - t0 > t_max:
                aborted = f"quá {t_max:.0f} s chưa đi hết – bánh kẹt / thiếu lực / encoder không có xung"
                break
            # chậm dần ở 15 cm cuối để không trôi quá vạch
            vc = max(0.035, min(v, 0.8 * left + 0.02))
            link.send_wheels(kin.inverse(vc, 0.0, 0.0))
            time.sleep(0.02)
    finally:
        link.stop()
        link.estop(True)                                  # phanh giữ cả 4 bánh
        raw_cmd = raw
        t_last = time.monotonic()
        while time.monotonic() - t_last < 0.8:            # vẫn cộng quãng trôi thêm trong lúc phanh
            time.sleep(0.02)
            raw += kin.forward(link.telemetry.rpm)[0] * 0.02
        link.estop(False)
        link.stop()
    if aborted:
        print(f"!! DỪNG SỚM: {aborted}. Chưa lưu gì.")
        return
    print(f"\nRobot đã dừng. Encoder đếm được {raw * 100:.1f} cm (trôi thêm khi phanh {(raw - raw_cmd) * 100:.1f} cm; "
          f"nhân hệ số cũ = {raw * k_old * 100:.1f} cm; lệch ngang theo encoder {side * 100:+.1f} cm, "
          f"xoay {math.degrees(th):+.1f}°).")
    real = _ask_cm(f"   Đo THẬT bằng thước được bao nhiêu cm? (đúng thì ≈ {dist * 100:.0f}; Enter = bỏ qua): ")
    if real is None:
        print("Bỏ qua – chưa lưu.")
        return
    k = new_odom_scale(raw, real / 100.0)
    err_cm = real - dist * 100.0
    print(f"   Thật {real:.1f} cm / mục tiêu {dist * 100:.0f} cm -> lệch {err_cm:+.1f} cm")
    if k is None or not (0.6 <= k <= 1.5):
        print(f"   !! Hệ số {k} vô lý (thật/encoder phải trong 0,6–1,5) – đo lại. Chưa lưu.")
        return
    if abs(err_cm) <= 1.0:
        print(f"   ĐẠT: sai ≤ 1 cm, giữ hệ số {k_old:.3f}.")
        return
    path = calib_path(cfg, PROJECT_DIR)
    save_calib(path, {"odom_scale": round(k, 4)})
    print(f"   Hệ số quãng đường: {k_old:.3f} -> {k:.3f}. ĐÃ LƯU {path} (main.py tự dùng).")
    print("   Kiểm tra lại: đưa robot về vạch, chạy lại lệnh này – lần này phải lệch ≤ 1–2 cm.")
    if abs(math.degrees(th)) > 5 or abs(side) > 0.05:
        print("   Lưu ý: robot đi lệch – xem tải đã đặt GIỮA xe chưa, sàn có ướt/trơn một bên không.")


def cmd_ident(link, args):
    print("NHẬN DẠNG ĐỘNG CƠ – kê robot lên để bánh quay tự do" if not args.on_floor
          else "NHẬN DẠNG ĐỘNG CƠ – trên sàn (robot sẽ chạy thẳng ~1 m)")
    input("Enter để bắt đầu...")
    link.query_params()
    dz_old = link.params.get("dz", cfg.PWM_DEADZONE)

    # 1) Vùng chết: tắt bù vùng chết, tăng duty dần
    link.set_param("dz", 0)
    time.sleep(0.2)
    start = [None] * 4
    ramp_s = 6.0

    def ramp(t):
        d = 0.5 * t / ramp_s
        link.send_open_loop([d] * 4)
        for i in range(4):
            if start[i] is None and abs(link.telemetry.rpm[i]) > 3.0:
                start[i] = d
    hold(link, ramp_s, ramp)
    hold(link, 1.0, lambda t: link.stop())
    link.set_param("dz", dz_old)
    print("Duty bắt đầu quay:", ", ".join(f"{WHEELS[i]}={s:.3f}" if s else f"{WHEELS[i]}=?" for i, s in enumerate(start)))
    valid = [s for s in start if s]
    if valid:
        dz = int(round(255 * min(valid) * 0.9))
        print(f"-> Gợi ý PWM_DEADZONE = {dz}  (hiện tại {cfg.PWM_DEADZONE})")

    # 2) Bậc thang vòng hở u = 0.5 cho từng bánh (dùng luồng debug 50 Hz)
    u_step = args.duty
    results = []
    rows = []
    for i in range(4):
        link.debug.clear()
        link.debug_motor(i)
        time.sleep(0.2)

        hold(link, 2.5, lambda t: link.send_open_loop([u_step] * 4))
        hold(link, 1.5, lambda t: link.stop())
        link.debug_motor(-1)
        time.sleep(0.2)
        samples = [s for s in link.debug if s.motor == i]
        if len(samples) < 20:
            print(f"  {WHEELS[i]}: thiếu dữ liệu debug")
            continue
        t0 = samples[0].t_ms
        ts = [(s.t_ms - t0) / 1000.0 for s in samples]
        ys = [s.y / cfg.MOTOR_RPM_NOMINAL for s in samples]
        us = [s.u for s in samples]
        k0 = next((k for k, u in enumerate(us) if abs(u) > 0.01), 0)
        t_start = ts[k0]
        y_ss = sum(y for t, y in zip(ts, ys) if t_start + 1.5 <= t <= t_start + 2.4) / max(
            1, sum(1 for t in ts if t_start + 1.5 <= t <= t_start + 2.4))
        target = 0.632 * y_ss
        tau = None
        for k in range(k0 + 1, len(ts)):
            if ys[k] >= target:
                y0, y1 = ys[k - 1], ys[k]
                frac = (target - y0) / (y1 - y0) if y1 != y0 else 0
                tau = (ts[k - 1] + frac * (ts[k] - ts[k - 1])) - t_start
                break
        kn = y_ss / u_step
        results.append((kn, tau))
        print(f"  {WHEELS[i]}: Kn = {kn:.3f}  tau = {tau if tau else float('nan'):.3f} s  (y_ss = {y_ss * cfg.MOTOR_RPM_NOMINAL:.1f} RPM)")
        rows += [(WHEELS[i], t, u, y * cfg.MOTOR_RPM_NOMINAL) for t, u, y in zip(ts, us, ys)]
    if results:
        kn = sum(r[0] for r in results) / len(results)
        taus = [r[1] for r in results if r[1]]
        tau = sum(taus) / len(taus) if taus else float("nan")
        print(f"\n-> Gợi ý: DOB_KN = {kn:.2f}   DOB_TAU_N = {tau:.3f}   (sửa robot/config.py rồi nạp lại)")
    OUT_DIR.mkdir(exist_ok=True)
    path = OUT_DIR / time.strftime("ident_%Y%m%d_%H%M%S.csv")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["wheel", "t_s", "u", "rpm"])
        w.writerows(rows)
    print(f"Dữ liệu: {path}")


def cmd_step(link, args):
    tgt = args.rpm
    profile = [(0.5, 0.0), (2.0, tgt), (1.5, tgt / 2), (2.0, -tgt / 2), (1.0, 0.0)]
    print(f"BẬC THANG VÒNG KÍN – bánh {WHEELS[args.wheel]}, đặt {tgt:.0f} RPM, bộ ĐK: "
          + ", ".join(MODE_NAMES[m] for m in args.modes))
    input("Kê robot lên (hoặc --on-floor có chỗ chạy ~2 m). Enter để bắt đầu...")
    curves = {}
    OUT_DIR.mkdir(exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    for mode in args.modes:
        link.set_controller(mode)
        link.reset_gains()
        time.sleep(0.3)
        link.debug.clear()
        link.debug_motor(args.wheel)
        time.sleep(0.1)
        for dur, r in profile:
            hold(link, dur, lambda t, r=r: link.send_wheels([r] * 4))
        link.stop()
        time.sleep(0.3)
        link.debug_motor(-1)
        time.sleep(0.2)
        s = [x for x in link.debug if x.motor == args.wheel]
        if not s:
            print(f"  {MODE_NAMES[mode]}: không có dữ liệu")
            continue
        t0 = s[0].t_ms
        curves[mode] = s
        iae = sum(abs(x.ym - x.y) for x in s) * cfg.CONTROL_PERIOD_MS / 1000.0
        path = OUT_DIR / f"step_{MODE_NAMES[mode].replace('+', '_')}_{stamp}.csv"
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "ref_rpm", "ym_rpm", "y_rpm", "u", "dhat", "Ke", "Kx", "Ku"])
            for x in s:
                w.writerow([(x.t_ms - t0) / 1000.0, x.ref, x.ym, x.y, x.u, x.dhat, *x.K])
        print(f"  {MODE_NAMES[mode]:8s}: IAE(ym - y) = {iae:.2f} RPM·s   -> {path.name}")
        time.sleep(1.0)
    link.set_controller(cfg.CONTROLLER_MODE)
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
        for mode, s in curves.items():
            t0 = s[0].t_ms
            t = [(x.t_ms - t0) / 1000.0 for x in s]
            ax[0].plot(t, [x.y for x in s], label=f"y – {MODE_NAMES[mode]}")
            ax[1].plot(t, [x.u for x in s], label=MODE_NAMES[mode])
            ax[2].plot(t, [x.dhat for x in s], label=MODE_NAMES[mode])
        any_s = next(iter(curves.values()))
        t0 = any_s[0].t_ms
        ax[0].plot([(x.t_ms - t0) / 1000.0 for x in any_s], [x.ym for x in any_s], "k--", label="mô hình mẫu y_m")
        ax[0].set_ylabel("Tốc độ (RPM)")
        ax[1].set_ylabel("u (duty)")
        ax[2].set_ylabel("d̂ (DOB)")
        ax[2].set_xlabel("Thời gian (s)")
        for a in ax:
            a.grid(alpha=0.3)
            a.legend(loc="upper right", fontsize=8)
        fig.suptitle(f"Đáp ứng tốc độ bánh {WHEELS[args.wheel]}")
        fig.tight_layout()
        png = OUT_DIR / f"step_{stamp}.png"
        fig.savefig(png, dpi=120)
        print(f"Đồ thị: {png}")
    except ImportError:
        print("Cài matplotlib để vẽ đồ thị: pip install matplotlib")


def cmd_tune(link, args):
    link.set_param(args.name, args.value)
    time.sleep(0.3)
    print("Phản hồi:", list(link.acks)[-1:] or "không có")
    print("Lưu ý: tham số mất khi reset Arduino – muốn lưu hãy sửa robot/config.py rồi flash_arduino.py")


def describe_arduino(link) -> bool:
    """In thông tin Arduino (firmware, mã cấu hình, cảm biến hướng). Trả về True nếu mọi thứ khớp."""
    info = link.info or {}
    print(f"  Cổng         : {link.port}")
    print(f"  Firmware     : {info.get('name', '?')} phiên bản {info.get('version', '?')}")
    if info.get("name") == SNIFFER_NAME:
        print("  " + SNIFFER_NOTE.replace("\n", "\n  "))
        print("  => Arduino CHƯA chạy firmware robot.")
        return False
    expected = fwconfig.config_hash(cfg)
    hash_ok = info.get("hash") == expected
    who = info.get("imu", 0)
    print(f"  Mã cấu hình  : Arduino {info.get('hash', '?')} / robot/config.py {expected}  -> "
          + ("KHỚP" if hash_ok else "KHÁC – nạp lại: python flash_arduino.py"))
    sensor = heading_sensor()
    imu_ok = True
    if sensor == "mpu6050_i2c":
        if not cfg.IMU_ENABLE:
            print("  MPU6050 I2C  : không dùng (IMU_ENABLE = False)")
        else:
            imu_ok = who != 0                 # firmware gửi WHO_AM_I của chip; 0 = không thấy
            print("  MPU6050 I2C  : " + ((f"CÓ (WHO_AM_I = 0x{who:02X})"
                                          + ("" if who == 0x68 else " – chip tương thích/nhái, vẫn dùng được"))
                                         if imu_ok else "KHÔNG THẤY – kiểm tra dây VCC 5V, GND, SDA->A4, SCL->A5"))
    elif sensor == "le_compass_v2" and getattr(cfg, "LE_COMPASS_ENABLE", False):
        print("  Cảm biến hướng: LE COMPASS V2 (UART 115200, firmware hỏi 'z' – la bàn trả 2 byte)")
        print("                 TX la bàn -> 4,7k -> A4 | A5 -> 4,7k -> RX la bàn + 2×4,7k xuống GND")
        tel = None
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.5:
            tel = link.telemetry
            if tel is not None and tel.yaw_ok:
                break
            time.sleep(0.05)
        imu_ok = tel is not None and tel.yaw_ok
        print("  Đọc la bàn   : " + (f"CÓ – góc hiện tại {tel.yaw:.1f}° (0° = hướng lúc Arduino khởi động)"
                                     if imu_ok else
                                     "KHÔNG ĐỌC ĐƯỢC – kiểm tra dây TX->4,7k->A4, A5->cầu phân áp->RX, +5V, GND"))
    elif sensor == "le_compass_v2":
        print("  Cảm biến hướng: LE COMPASS V2 (UART: GND, +5V, TX, RX – KHÔNG phải I2C)")
        print("                 LE_COMPASS_ENABLE = False -> firmware KHÔNG đọc la bàn, robot chạy KHÔNG giữ hướng.")
        print("                 Đo baud + khung dữ liệu: ROBOT MENU 10 -> 1 (bánh không quay).")
        if cfg.IMU_ENABLE:
            print("  !! Firmware này BẬT I2C trên A4/A5 (IMU_ENABLE = True, kiểu MPU6050 I2C):")
            print("     KHÔNG nối TX/RX của la bàn vào A4/A5 khi chạy firmware này.")
            if who:
                print(f"     (Arduino đang thấy 1 chip I2C trả lời WHO_AM_I = 0x{who:02X} ở A4/A5)")
    else:
        print("  Cảm biến hướng: không dùng (HEADING_SENSOR = \"none\") -> không giữ hướng")
    ok = hash_ok and imu_ok
    print("  => " + ("Arduino SẴN SÀNG." if ok else "Cần xử lý mục báo ở trên."))
    return ok


def cmd_params(link, args):
    describe_arduino(link)
    if (link.info or {}).get("name") == SNIFFER_NAME:
        return                                   # bản chẩn đoán không có tham số điều khiển
    print("  Tham số điều khiển trên Arduino:")
    p = link.query_params()
    for k, v in p.items():
        print(f"  {k:6s} = {v:g}")


LE_COMPASS_IMU_NOTE = ("Lệnh 'imu' chỉ dành cho MPU-6050 TRẦN nối I2C (SDA->A4, SCL->A5).\n"
                       "Cấu hình đang chọn la bàn LE COMPASS V2 (HEADING_SENSOR = \"le_compass_v2\"): đây là module UART\n"
                       "(GND, +5V, TX, RX) – KHÔNG nối TX/RX vào A4/A5 như SDA/SCL.\n"
                       "Đo tín hiệu la bàn: ROBOT MENU 10 -> 1 (python tools/le_compass_probe.py).")


def cmd_imu(link, args):
    """Thử cảm biến góc: MPU-6050 I2C hoặc la bàn LE COMPASS V2 (A4/A5) – kiểm tra dây, chiều dấu, thang đo."""
    who = (link.info or {}).get("imu", 0)
    le = heading_sensor() == "le_compass_v2" and getattr(cfg, "LE_COMPASS_ENABLE", False)
    if le:
        print("La bàn LE COMPASS V2 (firmware đọc qua A4/A5).")
    elif not cfg.IMU_ENABLE:
        raise SystemExit("IMU_ENABLE = False trong robot/config.py -> lệnh này chỉ dùng cho MPU-6050 I2C"
                         + ("\n" + LE_COMPASS_IMU_NOTE if heading_sensor() == "le_compass_v2" else ""))
    if not who and not le:
        if heading_sensor() == "le_compass_v2":
            raise SystemExit("Arduino KHÔNG thấy MPU-6050 I2C ở A4/A5.\n" + LE_COMPASS_IMU_NOTE)
        raise SystemExit("Arduino KHÔNG thấy MPU-6050. Kiểm tra: VCC->5V, GND->GND, SDA->A4, SCL->A5 "
                         "(không đảo SDA/SCL), rồi nhấn RESET trên Arduino / chạy lại lệnh này.")
    if not le:
        print(f"Thấy MPU-6050: WHO_AM_I = 0x{who:02X}"
              + ("" if who == 0x68 else "  (chip tương thích/nhái – vẫn dùng được nếu góc đo đúng)"))
    input("Đặt robot ĐỨNG YÊN trên sàn, cạnh robot thẳng theo 1 vạch mốc, nhấn Enter để đặt góc = 0 ...")
    link.acks.clear()
    link.gyro_zero()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0 and not any(a[:2] in (["OK", "G"], ["ERR", "G_IMU"], ["ERR", "G_MOVING"])
                                                  for a in link.acks):
        time.sleep(0.05)
    print("Phản hồi:", ",".join(list(link.acks)[-1]) if link.acks else "không có")
    print(f"Trong {args.seconds:.0f} s: xoay CHẬM robot bằng tay SANG TRÁI (ngược chiều kim đồng hồ, nhìn từ trên) "
          "ĐÚNG 90° theo vạch mốc (không nhấc robot) rồi giữ yên.")
    yaw = None
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.seconds:
        tel = link.telemetry
        yaw = tel.yaw if tel.yaw_ok else None
        print(f"\r  góc quay = {yaw:6.1f}°   " if yaw is not None else "\r  góc quay = --- (mất con quay)", end="")
        time.sleep(0.2)
    print()
    if yaw is None:
        raise SystemExit("Không đọc được góc – kiểm tra dây " + ("la bàn (A4/A5, +5V, GND)" if le else
                                                                  "I2C (lỏng / quá dài > 30 cm)"))
    d = (yaw + 180.0) % 360.0 - 180.0
    sign_name = "LE_COMPASS_YAW_SIGN" if le else "IMU_YAW_SIGN"
    sign = getattr(cfg, sign_name, 1)
    if 45 <= d <= 135:
        print(f"ĐÚNG CHIỀU: quay trái 90° -> góc đo được +{d:.1f}°. Giữ {sign_name} = {sign}")
        if le:
            k = cfg.LE_COMPASS_DEG_PER_UNIT * 90.0 / d
            print(f"  Thang đo: 90° thật / {d:.1f}° đo được. Nếu đã xoay ĐÚNG 90° mà lệch > 5°: sửa robot/config.py "
                  f"LE_COMPASS_DEG_PER_UNIT = {k:.4f} (đang {cfg.LE_COMPASS_DEG_PER_UNIT}) rồi nạp lại Arduino.")
    elif -135 <= d <= -45:
        print(f"NGƯỢC DẤU: quay trái mà góc GIẢM ({d:.0f}°). Sửa robot/config.py: {sign_name} = "
              f"{-sign} rồi nạp lại Arduino (python flash_arduino.py)")
    else:
        print(f"Góc đo được {d:.0f}° – chưa xoay đủ ~90° hoặc module gắn không nằm ngang. Thử lại.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("dir"); p.add_argument("--duty", type=float, default=0.3)
    p = sub.add_parser("count"); p.add_argument("--wheel", type=int, default=0); p.add_argument("--turns", type=int, default=10)
    p = sub.add_parser("enc"); p.add_argument("--duty", type=float, default=0.3); p.add_argument("--seconds", type=float, default=2.0)
    p.add_argument("--duty-all", type=float, default=0.5, help="duty lượt chạy cả 4 bánh (0 = bỏ lượt này)")
    p.add_argument("--both", action="store_true",
                   help="thử mỗi bánh cả 2 chiều TIẾN và LÙI -> chỉ ra dây chiều (IN1..IN4) bị hở / tráo chỗ")
    p.add_argument("--only", default=None, help="chỉ thử các bánh này, vd FR hoặc RL,RR")
    p.add_argument("--measure", action="store_true",
                   help="in điện áp phải đo ở chân L298N trong lúc bánh chạy (dùng kèm --seconds 30)")
    p = sub.add_parser("fix", help="hướng dẫn đo-sửa 1 bánh không quay")
    p.add_argument("--wheel", required=True, help="FL / FR / RL / RR")
    p.add_argument("--rev", action="store_true", help="sửa chiều LÙI (mặc định chiều TIẾN)")
    p.add_argument("--duty", type=float, default=0.3); p.add_argument("--minutes", type=float, default=10.0)
    p = sub.add_parser("live"); p.add_argument("--seconds", type=float, default=60.0); p.add_argument("--every", type=float, default=2.0)
    p = sub.add_parser("pattern"); p.add_argument("--speed", type=float, default=0.15)
    p = sub.add_parser("load"); p.add_argument("--speed", type=float, default=0.15)
    p.add_argument("--seconds", type=float, default=2.5); p.add_argument("--load", type=float, default=25.0)
    p.add_argument("--max-turn", type=float, default=30.0)
    p = sub.add_parser("di", help="đi thẳng đúng --dai mét theo encoder, nhập số đo thước -> hệ số quãng đường")
    p.add_argument("--dai", type=float, default=1.0, help="quãng đường (m), mặc định 1.0")
    p.add_argument("--speed", type=float, default=0.10, help="tốc độ (m/s), mặc định 0.10")
    p = sub.add_parser("ident"); p.add_argument("--duty", type=float, default=0.5); p.add_argument("--on-floor", action="store_true")
    p = sub.add_parser("step")
    p.add_argument("--wheel", type=int, default=0)
    p.add_argument("--rpm", type=float, default=50.0)
    p.add_argument("--modes", type=int, nargs="+", default=[0, 1, 2])
    p.add_argument("--on-floor", action="store_true")
    p = sub.add_parser("tune"); p.add_argument("name"); p.add_argument("value", type=float)
    sub.add_parser("params")
    p = sub.add_parser("imu"); p.add_argument("--seconds", type=float, default=15.0)
    args = ap.parse_args()

    busy = autorun_busy_msg()
    if busy:
        print(busy)
        return 1
    link = connect(args.port, allow_sniffer=(args.cmd == "params"))
    try:
        {"dir": cmd_dir, "count": cmd_count, "live": cmd_live, "enc": cmd_enc, "fix": cmd_fix, "pattern": cmd_pattern, "load": cmd_load,
         "di": cmd_di, "ident": cmd_ident,
         "step": cmd_step, "tune": cmd_tune, "params": cmd_params, "imu": cmd_imu}[args.cmd](link, args)
    except KeyboardInterrupt:
        print("\nDừng.")
    finally:
        link.stop()
        time.sleep(0.1)
        link.close()


if __name__ == "__main__":
    sys.exit(main())
