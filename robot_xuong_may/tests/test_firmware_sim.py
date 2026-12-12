# -*- coding: utf-8 -*-
"""
FIRMWARE ARDUINO CHẠY TRÊN CHIP ATmega328P MÔ PHỎNG (simavr) – kiểm tra cả lúc CHẠY, không chỉ biên dịch.

1. Biên dịch firmware/robot_firmware với Arduino AVR core THẬT (cờ biên dịch giống arduino-cli, board UNO)
2. Nạp file .elf vào ATmega328P ảo, mô hình 4 động cơ đọc PWM + chân chiều quay, tạo xung encoder,
   con quay MPU-6050 giả trên I2C (A4/A5) – chạy 2 lần: CÓ và KHÔNG gắn MPU-6050 (firmware biên dịch với
   IMU_ENABLE = True), và 1 lần với LA BÀN LE COMPASS V2 giả (UART hỏi – đáp, đúng cấu hình đang giao).
3. Gửi lệnh qua UART như Raspberry Pi: ?, W, D, P, Q, E, S, G, lệnh sai
Cần (Linux): apt install gcc-avr avr-libc arduino-core-avr simavr libsimavr-dev libelf-dev
Thiếu công cụ -> bỏ qua (skip).
"""
import re
import shutil
import subprocess
import types
from pathlib import Path

import pytest

from robot import config, fwconfig

ROOT = Path(__file__).resolve().parent.parent
CORE = Path("/usr/share/arduino/hardware/arduino/avr")
HIL = Path(__file__).parent / "firmware_sim" / "hil.c"
DEF = ["-mmcu=atmega328p", "-DF_CPU=16000000L", "-DARDUINO=10819", "-DARDUINO_AVR_UNO", "-DARDUINO_ARCH_AVR"]


def _need():
    for tool in ("avr-gcc", "avr-g++", "avr-size", "gcc"):
        if shutil.which(tool) is None:
            pytest.skip(f"thiếu {tool}")
    if not (CORE / "cores" / "arduino" / "Arduino.h").exists():
        pytest.skip("thiếu Arduino AVR core (apt install arduino-core-avr)")
    if not Path("/usr/include/simavr/sim_avr.h").exists():
        pytest.skip("thiếu simavr (apt install simavr libsimavr-dev libelf-dev)")


def variant(**over):
    """Bản sao cấu hình robot/config.py với vài mục đổi (để thử các kiểu đấu A4/A5)."""
    ns = types.SimpleNamespace(**{k: getattr(config, k) for k in dir(config) if k.isupper()})
    for k, v in over.items():
        setattr(ns, k, v)
    return ns


IMU_CFG = dict(IMU_ENABLE=True, LE_COMPASS_ENABLE=False)


def build_firmware(out: Path, cfg=None) -> Path:
    """cfg = None: biên dịch đúng thư mục firmware (config_gen.h đang giao). Có cfg: chép sketch ra `out`
    và sinh config_gen.h riêng cho cấu hình đó."""
    if cfg is None:
        return build_sketch(out, fwconfig.FIRMWARE_DIR / "robot_firmware.ino", wire=True)
    src = out / "robot_firmware"
    src.mkdir(exist_ok=True)
    for name in fwconfig.FIRMWARE_SOURCES:
        shutil.copy(fwconfig.FIRMWARE_DIR / name, src / name)
    (src / "config_gen.h").write_text(fwconfig.generate_header(cfg)[0], encoding="utf-8")
    return build_sketch(out, src / "robot_firmware.ino", wire=True)


def build_sketch(out: Path, ino: Path, wire: bool = True) -> Path:
    """Biên dịch 1 sketch + Arduino AVR core (cờ giống arduino-cli, board UNO) -> file .elf trong `out`."""
    inc = ["-I", str(CORE / "cores" / "arduino"), "-I", str(CORE / "variants" / "standard")]
    cfl = ["-c", "-g", "-Os", "-w", "-std=gnu11", "-ffunction-sections", "-fdata-sections", "-flto", "-fno-fat-lto-objects"]
    cxx = ["-c", "-g", "-Os", "-std=gnu++11", "-fpermissive", "-fno-exceptions", "-ffunction-sections",
           "-fdata-sections", "-fno-threadsafe-statics", "-Wno-error=narrowing", "-flto"]
    srcs = sorted((CORE / "cores" / "arduino").iterdir())
    if wire:
        wdir = CORE / "libraries" / "Wire" / "src"
        inc += ["-I", str(wdir), "-I", str(wdir / "utility")]
        srcs += [wdir / "Wire.cpp", wdir / "utility" / "twi.c"]
    objs = []
    for f in srcs:
        o = out / (f.name + ".o")
        if f.suffix == ".c":
            cmd = ["avr-gcc", *cfl, *DEF, *inc, str(f), "-o", str(o)]
        elif f.suffix == ".cpp":
            cmd = ["avr-g++", *cxx, "-w", *DEF, *inc, str(f), "-o", str(o)]
        elif f.suffix == ".S":
            cmd = ["avr-gcc", "-c", "-g", "-x", "assembler-with-cpp", "-flto", *DEF, *inc, str(f), "-o", str(o)]
        else:
            continue
        subprocess.run(cmd, check=True, capture_output=True)
        objs.append(str(o))
    sk = out / "sketch.o"
    r = subprocess.run(["avr-g++", *cxx, "-Wall", "-Wextra", *DEF, *inc, "-I", str(ino.parent), "-x", "c++",
                        str(ino), "-o", str(sk)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert "warning" not in r.stderr.lower(), r.stderr            # firmware không có cảnh báo
    elf = out / (ino.stem + ".elf")
    subprocess.run(["avr-gcc", "-w", "-Os", "-g", "-flto", "-fuse-linker-plugin", "-Wl,--gc-sections",
                    "-mmcu=atmega328p", "-o", str(elf), str(sk), *objs, "-lm"], check=True, capture_output=True)
    return elf


def test_delivered_header_matches_config():
    """config_gen.h trong thư mục firmware phải khớp robot/config.py (flash_arduino.py tự sinh lại)."""
    assert fwconfig.HEADER_PATH.read_text(encoding="utf-8") == fwconfig.generate_header(config)[0], \
        "config_gen.h cũ – chạy flash_arduino.py --compile-only hoặc fwconfig.write_header"


def _build(out: Path, cfg):
    elf = build_firmware(out, cfg)
    size = subprocess.run(["avr-size", "-C", "--mcu=atmega328p", str(elf)], capture_output=True, text=True).stdout
    prog = int(re.search(r"Program:\s+(\d+)", size).group(1))
    data = int(re.search(r"Data:\s+(\d+)", size).group(1))
    exe = out / "hil"
    subprocess.run(["gcc", "-O2", "-o", str(exe), str(HIL), "-lsimavr", "-lelf", "-lm"], check=True, capture_output=True)
    return exe, elf, prog, data, (cfg if cfg is not None else config)


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    """Firmware kiểu MPU-6050 I2C (IMU_ENABLE = True) – để thử nhánh con quay."""
    _need()
    return _build(tmp_path_factory.mktemp("fw"), variant(**IMU_CFG))


@pytest.fixture(scope="module")
def built_cmp(tmp_path_factory):
    """Firmware ĐÚNG cấu hình đang giao (la bàn LE COMPASS V2 trên A4/A5)."""
    _need()
    assert config.LE_COMPASS_ENABLE and not config.IMU_ENABLE, "cấu hình giao: LE_COMPASS_ENABLE = True"
    test_delivered_header_matches_config()
    return _build(tmp_path_factory.mktemp("fwc"), None)


class Log(str):
    """Nhật ký chạy + độ lệch thời gian (firmware đo con quay ~0.7 s lúc khởi động)."""
    offset = 0.0
    kind = "co_mpu6050"
    cfg = None


def _run(built, *extra):
    exe, elf, _, _, cfg = built
    r = subprocess.run([str(exe), str(elf), *extra], capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stdout[-2000:]
    log = Log(r.stdout)
    log.offset = float(re.search(r"^OFFSET ([\d.]+)", r.stdout, re.M).group(1))
    log.cfg = cfg
    return log


@pytest.fixture(scope="module")
def cmp_log(built_cmp):
    log = _run(built_cmp, "--le-compass")
    log.kind = "le_compass"
    return log


@pytest.fixture(scope="module", params=["co_mpu6050", "khong_mpu6050", "le_compass"])
def run_log(request):
    if request.param == "le_compass":
        b = request.getfixturevalue("built_cmp")
        log = request.getfixturevalue("cmp_log")
    else:
        b = request.getfixturevalue("built")
        log = _run(b) if request.param == "co_mpu6050" else _run(b, "--no-imu")
        log.kind = request.param
    return log, b[2], b[3]


@pytest.fixture(scope="module")
def imu_log(built):
    return _run(built)


def telemetry(log, t0, t1):
    """Các dòng T trong khoảng [t0, t1] của KỊCH BẢN (đã cộng độ lệch khởi động)."""
    off = getattr(log, "offset", 0.0)
    rows = []
    for m in re.finditer(r"^([\d.]+) <- T,(.*)$", log, re.M):
        t = float(m.group(1))
        if t0 + off <= t <= t1 + off:
            f = m.group(2).split(",")
            rows.append((t, [float(x) for x in f[1:5]], int(f[9]) & 7, [float(x) for x in f[5:9]],
                         int(f[9]), float(f[12])))
    return rows


def test_fits_in_arduino_uno(run_log):
    _, prog, data = run_log
    assert prog < 32256 * 0.75            # bộ nhớ chương trình UNO (trừ bootloader)
    assert data < 2048 * 0.55             # chừa ≥ 900 byte RAM cho ngăn xếp


def test_boot_info_and_config_hash(run_log):
    log = run_log[0]
    first = re.search(r"^([\d.]+) <- (I,ROBOT_FW,[^\n]*)$", log, re.M)
    assert first and float(first.group(1)) < 0.1 + log.offset
    f = first.group(2).split(",")
    assert f[3] == fwconfig.config_hash(log.cfg)
    assert int(f[6]) == (0x68 if log.offset else 0)          # WHO_AM_I của MPU-6050 (0 = không gắn)


def test_speed_loop_tracks_50_rpm(run_log):
    rows = telemetry(run_log[0], 1.2, 2.3)
    assert rows and all(45 <= v <= 55 for _, rpm, _, _, _, _ in rows for v in rpm), rows[:3]
    assert all(fl == 0 for _, _, fl, _, _, _ in rows)


def test_command_timeout_stops_motors(run_log):
    rows = telemetry(run_log[0], 2.95, 3.55)
    assert rows and all(fl & 2 for _, _, fl, _, _, _ in rows)   # cờ mất lệnh
    assert all(abs(v) < 6 for v in rows[-1][1])


def test_mecanum_reverse_pattern(run_log):
    rows = telemetry(run_log[0], 3.88, 4.09)                  # W,-40,40,-40,40 trước khi dừng khẩn
    assert rows
    for _, (fl_, fr, rl, rr), _, _, _, _ in rows:
        assert fl_ < -28 and fr > 28 and rl < -28 and rr > 28


def test_estop_and_bad_commands(run_log):
    log = run_log[0]
    assert "<- A,OK,E,1" in log and "<- A,OK,E,0" in log
    rows = telemetry(log, 4.12, 4.69)                          # E,1 lúc 4.10 s, vẫn gửi W tới 4.55 s
    assert rows and all(fl & 1 for _, _, fl, _, _, _ in rows)  # cờ dừng khẩn chốt
    assert all(u == 0.0 for _, _, _, us, _, _ in rows for u in us)   # PWM = 0: lệnh W bị BỎ QUA khi dừng khẩn
    assert all(abs(v) < 2.5 for v in rows[-1][1])               # bánh đã dừng
    assert all(fl == 0 for _, _, fl, _, _, _ in telemetry(log, 4.72, 4.80))  # E,0 xóa được
    assert "<- A,ERR,CMD" in log and "<- A,ERR,W" in log
    assert "<- A,OK,P,gie,7.0000" in log and "<- P,gie,7.0000" in log


# ---------------------------------------------------------------------
#  CON QUAY MPU-6050
# ---------------------------------------------------------------------
def test_imu_yaw_integrates_rotation(imu_log):
    """Kịch bản: quay trái 30 °/s trong 1 s (lúc 1.0–2.0 s) -> góc yaw ≈ +30°, cờ bit3 = góc hợp lệ."""
    before = telemetry(imu_log, 0.40, 0.95)
    after = telemetry(imu_log, 2.10, 2.35)
    assert before and after
    assert all(full & 8 for *_, full, _ in before + after)
    assert all(abs(y) < 0.5 or abs(y - 360) < 0.5 for *_, y in before)     # độ lệch 0 đã được trừ
    assert all(28.5 <= y <= 31.5 for *_, y in after), [r[-1] for r in after]


def test_imu_still_drift_is_compensated(imu_log):
    """Đứng yên (3.0–5.2 s) mà độ lệch 0 của con quay trôi 40 LSB (0.3 °/s) -> góc gần như không đổi."""
    rows = telemetry(imu_log, 3.6, 5.2)
    assert rows
    ys = [y for *_, y in rows]
    assert max(ys) - min(ys) < 1.0, ys


def test_imu_recalibrate_command(imu_log):
    assert "<- A,OK,G" in imu_log
    rows = telemetry(imu_log, 6.0, 6.2)
    assert rows and all(abs(y) < 0.5 or abs(y - 360) < 0.5 for *_, y in rows)


def test_no_imu_flags_and_g_error(run_log):
    """Không gắn MPU-6050: khởi động ngay, cờ bit3 = 0, lệnh G báo lỗi; các kiểm thử tốc độ / mất lệnh /
    dừng khẩn ở trên cũng chạy với kịch bản 'khong_mpu6050' -> điều khiển bánh vẫn bình thường."""
    log = run_log[0]
    if log.kind != "khong_mpu6050":
        pytest.skip("kịch bản có cảm biến góc")
    rows = telemetry(log, 0.4, 2.3)
    assert rows and all(not (full & 8) for *_, full, _ in rows)
    assert "<- A,ERR,G_IMU" in log


# ---------------------------------------------------------------------
#  LA BÀN LE COMPASS V2 (UART hỏi 'z' – đáp 2 byte, A5 -> RX la bàn, TX la bàn -> A4)
#  La bàn giả mô phỏng đúng số đo thật 09/12/2026: 115200 8N1, trả sau ~8 µs, 1/5 lần bận (300 µs),
#  giá trị 16 bit cộng dồn 0,1°/đơn vị, TĂNG khi quay trái.
# ---------------------------------------------------------------------
def _cmp_stats(log):
    m = re.search(r"^CMP z=(\d+) rep=(\d+) busy=(\d+) fe=(\d+) jit=([\d.]+)$", log, re.M)
    cli = float(re.search(r"^CLI_MAX ([\d.]+)$", log, re.M).group(1))
    e = re.search(r"^ENC edges=(\d+) lost=(\d+)$", log, re.M)
    return (int(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4)), float(m.group(5)), cli,
            int(e.group(1)), int(e.group(2)))


def _yaws(log, t0, t1):
    return [(full, y) for *_, full, y in telemetry(log, t0, t1)]


def test_le_compass_yaw_follows_rotation_across_16bit_wrap(cmp_log):
    """Quay trái 30 °/s trong 1 s (1.0–2.0 s), giá trị la bàn đi từ 32500 qua 32767 (tràn 16 bit) -> +30,0°."""
    before = _yaws(cmp_log, 0.40, 0.95)
    after = _yaws(cmp_log, 2.10, 2.45)
    assert before and after
    assert all(full & 8 for full, _ in before + after)
    assert all(abs(y) < 0.05 or abs(y - 360) < 0.05 for _, y in before)
    assert all(29.7 <= y <= 30.3 for _, y in after), after


def test_le_compass_rejects_garbage_and_resyncs_after_jump(cmp_log):
    """2.5 s: 1 lần trả rác (đảo bit 14) -> bỏ; 3.0 s: la bàn tự đổi mốc (-2000°) -> lấy mốc mới, góc KHÔNG nhảy."""
    rows = _yaws(cmp_log, 2.50, 3.95)
    assert rows and all(29.7 <= y <= 30.3 for _, y in rows), rows


def test_le_compass_silence_clears_flag_then_recovers(cmp_log):
    """4.0–4.6 s la bàn không trả lời -> sau 0,3 s cờ góc hợp lệ = 0, có lại thì đọc tiếp, góc giữ nguyên."""
    lost = _yaws(cmp_log, 4.35, 4.58)
    back = _yaws(cmp_log, 4.75, 5.25)
    assert lost and all(not (full & 8) for full, _ in lost)
    assert back and all(full & 8 and 29.7 <= y <= 30.3 for full, y in back), back


def test_le_compass_g_sets_zero(cmp_log):
    assert "<- A,OK,G" in cmp_log
    rows = _yaws(cmp_log, 5.40, 6.20)
    assert rows and all(full & 8 and (abs(y) < 0.05 or abs(y - 360) < 0.05) for full, y in rows), rows


def test_le_compass_timing_and_encoder_safety(cmp_log):
    """Hỏi ~50 lần/s, phát 'z' đúng khung, khóa ngắt < 0,3 ms, KHÔNG mất xung encoder kể cả lúc 100 RPM."""
    z, rep, busy, fe, jit, cli, edges, lost = _cmp_stats(cmp_log)
    assert z >= 340 and fe == 0 and jit < 0.15
    assert busy >= z // 6                                   # có lần la bàn bận -> firmware bỏ, không treo
    assert cli < 300.0, cli
    assert edges > 20000 and lost <= edges * 0.002, (edges, lost)
    rows = telemetry(cmp_log, 7.05, 7.40)                   # W,100 từ 6.30 s
    assert rows and all(94 <= abs(v) <= 106 for _, rpm, _, _, _, _ in rows for v in rpm), rows[-1]


# ---------------------------------------------------------------------
#  ENCODER 1 KÊNH: DỪNG / ĐẢO CHIỀU KHÔNG ĐƯỢC CHẠY MẤT KIỂM SOÁT
#  (lỗi thật 12/12: motor_test dir chạy vòng hở rồi S -> bánh RR quay ngược hết tốc độ)
# ---------------------------------------------------------------------
@pytest.fixture(scope="module")
def stop_log(built_cmp):
    return _run(built_cmp, "--stop")


def _phys(log, t0, t1):
    """RPM THẬT của 4 động cơ trong mô hình (dấu theo chân IN, đã qua MOTOR_INVERT)."""
    rows = []
    for m in re.finditer(r"^([\d.]+)\s+\[động cơ vật lý RPM: ([-\d. ]+)\]$", log, re.M):
        t = float(m.group(1))
        if t0 <= t <= t1:
            rows.append((t, [float(x) for x in m.group(2).split()]))
    return rows


def test_stop_after_open_loop_does_not_run_away(stop_log):
    """Như motor_test dir/enc: vòng hở 30% (TIẾN rồi LÙI) cả 4 bánh, gửi S rồi ngừng gửi -> bánh phải ĐỨNG YÊN,
    không quay ngược lại hết tốc độ (encoder 1 kênh đếm sai chiều -> phản hồi dương)."""
    for t0, t1 in ((3.2, 4.45), (11.8, 13.0)):
        rows = _phys(stop_log, t0, t1)
        assert rows and all(abs(v) < 3 for _, rpm in rows for v in rpm), [r for r in rows if max(map(abs, r[1])) >= 3][:3]


def test_closed_loop_stop_and_sudden_reversal_track_then_stop(stop_log):
    """W,+60 -> W,0: dừng hẳn. W,+60 -> W,-60 đột ngột: bánh phải đảo chiều THẬT và bám -60 (không vọt 105 RPM),
    rồi S thì dừng hẳn."""
    assert all(abs(v) < 3 for _, rpm in _phys(stop_log, 6.2, 6.5) for v in rpm)
    cmd = (-60, 60, -60, 60)
    rows = telemetry(stop_log, 7.95, 8.28)
    assert rows and all(abs(m - c) <= 12 for _, rpm, _, _, _, _ in rows for m, c in zip(rpm, cmd)), rows[-1]
    phys = _phys(stop_log, 7.95, 8.28)
    for _, rpm in phys:
        for i, v in enumerate(rpm):
            want = cmd[i] * (-1 if config.MOTOR_INVERT[i] else 1)
            assert v * want > 0 and 45 <= abs(v) <= 75, (i, v, want)
    assert all(abs(v) < 3 for _, rpm in _phys(stop_log, 9.0, 9.5) for v in rpm)
