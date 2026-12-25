# -*- coding: utf-8 -*-
"""Script bash cho Raspberry Pi: cú pháp, MENU ROBOT (giải mã nguồn điện), tạo biểu tượng màn hình nền."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
BASH = shutil.which("bash")
pytestmark = pytest.mark.skipif(BASH is None or os.name == "nt", reason="cần bash (Linux / Raspberry Pi)")


@pytest.mark.parametrize("script", sorted(p.name for p in (ROOT / "scripts").glob("*.sh")))
def test_syntax(script):
    subprocess.run([BASH, "-n", str(ROOT / "scripts" / script)], check=True)


def _fake_project(tmp_path, throttled):
    proj = tmp_path / "proj"
    (proj / "scripts").mkdir(parents=True)
    for name in ("menu.sh", "tao_bieu_tuong.sh", "chay_tram.sh"):
        shutil.copy(ROOT / "scripts" / name, proj / "scripts" / name)
    venv = proj / ".venv" / "bin"
    venv.mkdir(parents=True)
    (venv / "activate").write_text(f'export PATH="{venv}:$PATH"\n')
    (venv / "python").write_text("#!/bin/sh\necho PYTHON \"$@\"\n")
    (venv / "python").chmod(0o755)
    bin_ = tmp_path / "bin"
    bin_.mkdir()
    (bin_ / "vcgencmd").write_text(
        "#!/bin/sh\ncase \"$1\" in get_throttled) echo throttled=%s;; measure_temp) echo \"temp=50.0'C\";; esac\n"
        % throttled)
    (bin_ / "vcgencmd").chmod(0o755)
    env = dict(os.environ, PATH=f"{bin_}{os.pathsep}{os.environ['PATH']}", TERM="dumb", HOME=str(tmp_path / "home"))
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    return proj, env


def _menu(proj, env, keys):
    r = subprocess.run([BASH, str(proj / "scripts" / "menu.sh")], input=keys, capture_output=True,
                       text=True, env=env, timeout=30)
    assert r.returncode == 0, r.stderr
    return r.stdout


@pytest.mark.parametrize("val,expect", [
    ("0x0", "TỐT: nguồn ổn định"),
    ("0x50000", "Đã TỪNG thiếu điện"),
    ("0x50005", "ĐANG THIẾU ĐIỆN"),
])
def test_menu_power_check(tmp_path, val, expect):
    proj, env = _fake_project(tmp_path, val)
    out = _menu(proj, env, "4\n\n0\n")
    assert expect in out and f"throttled={val}" in out


def test_menu_runs_tools_and_guards_display(tmp_path):
    proj, env = _fake_project(tmp_path, "0x0")
    out = _menu(proj, env, "2\n\n3\n\n5\n\n7\n\n11\n\n12\n\n42\n\n0\n")
    assert "PYTHON examples/01_xem_camera.py --frames 30" in out
    assert "PYTHON tools/motor_test.py params" in out
    assert "PYTHON training/test_model.py" in out                # mục 12 chạy được không cần màn hình
    assert out.count("Pi chưa vào màn hình desktop") == 3        # mục 3, 7 và 11 cần màn hình
    assert "command not found" not in out
    assert "Chưa có mục '42'" in out


def test_menu_flash_asks_before_flashing(tmp_path):
    proj, env = _fake_project(tmp_path, "0x0")
    out = _menu(proj, env, "8\n\n\n8\nc\n\n0\n")              # lần 1: Enter = hủy; lần 2: c = nạp
    assert "Đã hủy." in out
    assert out.count("PYTHON flash_arduino.py") == 1
    assert "GIỮ NGUYÊN" in out                                    # dây la bàn A4/A5 không rút khi nạp


def test_menu_without_install_says_so(tmp_path):
    proj, env = _fake_project(tmp_path, "0x0")
    shutil.rmtree(proj / ".venv")
    r = subprocess.run([BASH, str(proj / "scripts" / "menu.sh")], input="\n", capture_output=True, text=True, env=env)
    assert r.returncode == 1 and "install_pi.sh" in r.stdout


def test_desktop_icon_and_alias_once(tmp_path):
    proj, env = _fake_project(tmp_path, "0x0")
    home = Path(env["HOME"])
    home.mkdir()
    for _ in range(2):                                            # chạy 2 lần: không thêm trùng alias
        subprocess.run([BASH, str(proj / "scripts" / "tao_bieu_tuong.sh")], check=True, env=env,
                       capture_output=True)
    desk = (home / "Desktop" / "robot-menu.desktop").read_text()
    assert "Name=ROBOT MENU" in desk and f"{proj}/scripts/menu.sh" in desk
    assert (home / ".local/share/applications/robot-menu.desktop").exists()
    assert (home / ".bashrc").read_text().count("alias robot=") == 1


def test_menu_usb_diagnosis(tmp_path):
    proj, env = _fake_project(tmp_path, "0x50005")
    bin_ = tmp_path / "bin"
    for name, body in {"lsusb": "echo 'Bus 001 Device 005: ID 2341:0043 Arduino SA Uno R3'",
                       "journalctl": "echo 'usb 1-1.3: USB disconnect, device number 5'; "
                                     "echo 'hwmon hwmon1: Undervoltage detected!'",
                       "systemctl": "echo inactive"}.items():
        (bin_ / name).write_text("#!/bin/sh\n" + body + "\n")
        (bin_ / name).chmod(0o755)
    out = _menu(proj, env, "9\n\n0\n")
    assert "2341:0043 Arduino" in out and "USB disconnect" in out and "Undervoltage detected" in out
    assert "ĐANG THIẾU ĐIỆN" in out and "inactive" in out
    assert "PYTHON -c" in out                        # liệt kê cổng serial bằng Python của .venv


def test_hardware_submenu(tmp_path):
    proj, env = _fake_project(tmp_path, "0x0")
    keys = ("10\n"
            "1\nd\n\n"         # la bàn LE COMPASS V2: d = chỉ đo (không quay bánh)
            "2\n2\n\n"        # encoder bánh số 2 -> --wheel 1
            "2\n7\n\n"        # số bánh sai
            "3\n\n\n"         # chiều quay: Enter = hủy
            "5\nc\n\n"        # nhận dạng: c = chạy
            "0\n"              # về menu chính
            "0\n")
    out = _menu(proj, env, keys)
    assert "PYTHON tools/le_compass_probe.py" in out and "PYTHON flash_arduino.py --sniffer" not in out
    assert "PYTHON tools/motor_test.py imu" not in out             # LE COMPASS V2 không phải MPU-6050 I2C
    assert "PYTHON tools/motor_test.py count --wheel 1 --turns 10" in out
    assert "Chỉ gõ 1, 2, 3 hoặc 4." in out
    assert "Đã hủy." in out and "PYTHON tools/motor_test.py dir" not in out
    assert "PYTHON tools/motor_test.py ident" in out


def test_menu_ignores_stray_keys(tmp_path):
    """Chụp màn hình bằng Windows+Shift+S lúc chuột ở màn hình Pi -> ô gõ có thêm ^[S: menu vẫn hiểu đúng số."""
    proj, env = _fake_project(tmp_path, "0x0")
    out = _menu(proj, env, "\x1bS5\n\n 4 \n\n10\n\x1bs1\n\x1bSd\n\n0\n\x1bS0\n")
    assert "PYTHON tools/motor_test.py params" in out
    assert "TỐT: nguồn ổn định" in out
    assert "PYTHON tools/le_compass_probe.py" in out
    assert "Chưa có mục" not in out


def test_le_compass_menu_flow(tmp_path):
    """Mục 10 -> 1: hiện cách đấu 3 dây (RX KHÔNG nối, không nối Pi), hỏi trước khi nạp bản chẩn đoán,
    chỉ đo sau khi người dùng xác nhận đã đấu dây, cuối cùng nhắc rút TX khỏi A4 + nạp lại firmware robot."""
    proj, env = _fake_project(tmp_path, "0x0")
    keys = ("10\n"
            "1\n\n\n"          # Enter = hủy -> không nạp, không đo
            "1\nc\nh\n\n"      # c = nạp bản chẩn đoán; h = hủy trước khi đo
            "1\nc\n\n\n"       # c = nạp; Enter = đã đấu dây -> đo
            "0\n0\n")
    out = _menu(proj, env, keys)
    for text in ("La bàn RX  -> KHÔNG NỐI", "điện trở 1 kΩ -> Arduino A4", "KHÔNG nối dây la bàn nào vào Raspberry Pi",
                 "chỉ nối TX vào A4 SAU KHI đã nạp bản chẩn đoán"):
        assert text in out
    assert out.count("PYTHON flash_arduino.py --sniffer") == 2
    assert out.count("PYTHON tools/le_compass_probe.py") == 1
    assert out.count("RÚT dây TX la bàn khỏi A4") == 2 and "mục 8" in out


def _fake_systemctl(tmp_path, rc):
    bin_ = tmp_path / "bin"
    bin_.mkdir(exist_ok=True)
    f = bin_ / "systemctl"
    f.write_text(f"#!/bin/sh\nexit {rc}\n")
    f.chmod(0o755)
    return bin_


@pytest.mark.parametrize("rc, busy", [(0, True), (3, False)])
def test_autorun_busy_msg(tmp_path, monkeypatch, rc, busy):
    """Robot đang TỰ CHẠY (dịch vụ systemd) -> công cụ khác báo dừng trước thay vì tranh cổng Arduino."""
    from robot.serial_link import autorun_busy_msg
    monkeypatch.setenv("PATH", f"{_fake_systemctl(tmp_path, rc)}:{os.environ['PATH']}")
    monkeypatch.delenv("INVOCATION_ID", raising=False)
    msg = autorun_busy_msg()
    assert bool(msg) is busy
    if busy:
        assert "tu_chay.sh dung" in msg
        monkeypatch.setenv("INVOCATION_ID", "abc")     # chính dịch vụ đang chạy main.py -> không chặn
        assert autorun_busy_msg() == ""


def test_tu_chay_status_without_unit():
    r = subprocess.run([BASH, str(ROOT / "scripts" / "tu_chay.sh"), "trangthai"], capture_output=True,
                       text=True)
    if Path("/etc/systemd/system/robot-tu-chay.service").exists():
        pytest.skip("máy này đã bật tự chạy")
    assert r.returncode == 0 and "TẮT" in r.stdout


def test_menu_13_runs_station_script(tmp_path):
    proj, env = _fake_project(tmp_path, "0x0")
    out = _menu(proj, env, "13\n\nk\nk\n\n\n\n0\n")        # không màn hình: chạy tiếp; bỏ qua 2 bước đo
    assert "CHẠY ĐẾN 3 TRẠM" in out
    assert "PYTHON main.py --fullscreen --auto-start" in out


def _chay_tram(tmp_path, keys, calib=None, args=()):
    env = dict(os.environ, PY="python3", CHAY_TRAM_THU="1", XDG_RUNTIME_DIR=str(tmp_path),
               ROBOT_CALIB_FILE=str(tmp_path / "hc.json"))
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    if calib is not None:
        (tmp_path / "hc.json").write_text(calib)
    r = subprocess.run([BASH, str(ROOT / "scripts" / "chay_tram.sh"), *args], input=keys, capture_output=True,
                       text=True, env=env, timeout=60, cwd=str(ROOT))
    assert r.returncode == 0, r.stdout + r.stderr
    return r.stdout


def test_chay_tram_calibrates_first_then_runs_with_screen_options(tmp_path):
    out = _chay_tram(tmp_path, "c\nc\nc\n\n\n", args=("--lane-offset", "0.5"))
    assert "KHÔNG thấy màn hình" in out
    assert "tools/motor_test.py di --dai 1.0" in out              # chưa hiệu chỉnh -> đo quãng đường
    assert "training/test_model.py --hieu-chinh 1.0" in out       # và khoảng cách camera
    assert ("main.py --fullscreen --auto-start --no-compass --speed 0.6 --lane --no-floor --lane-offset 0.5"
            in out)


def test_chay_tram_skips_calibration_when_done(tmp_path):
    out = _chay_tram(tmp_path, "\n\n\n", calib='{"odom_scale": 0.95, "marker_h_m": {"tram_1": 0.04}}')
    assert "motor_test.py di" not in out and "--hieu-chinh" not in out
    assert "main.py --fullscreen" in out


def test_chay_tram_passes_measured_distances(tmp_path):
    calib = '{"odom_scale": 0.95, "marker_h_m": {"tram_1": 0.04}}'
    out = _chay_tram(tmp_path, "\n1,5 1,4 140\n\n", calib=calib)
    assert "--lane --no-floor --tram-cach 1.5,1.4,1.4" in out
    out = _chay_tram(tmp_path, "\nabc\n\n", calib=calib)                   # gõ sai -> chạy không khoảng cách
    assert "không hợp lệ" in out and "--tram-cach" not in out.split("main.py")[-1]
    out = _chay_tram(tmp_path, "\n\n\n", calib='{"odom_scale": 0.95, "marker_h_m": {"tram_1": 0.04}, '
                                                    '"tram_cach": "1.6,1.3,1.3"}')   # Enter = dùng lần trước
    assert "--tram-cach 1.6,1.3,1.3" in out
