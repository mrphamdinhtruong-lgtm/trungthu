"""Tự chạy khi bật aptomat: đếm ngược rồi mới chạy, tắt la bàn thì không báo lỗi la bàn,
dịch vụ systemd chọn được chế độ có / không màn hình."""
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
BASH = shutil.which("bash")
posix_only = pytest.mark.skipif(os.name != "posix" or BASH is None, reason="cần bash (Linux / Pi)")


def _run_main(args, seconds):
    env = dict(os.environ, PYTHONUNBUFFERED="1", INVOCATION_ID="test")   # không bị chặn bởi kiểm tra dịch vụ
    p = subprocess.Popen([sys.executable, "main.py", "--no-gui", "--verbose", *args], cwd=ROOT, env=env,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(seconds)
    p.send_signal(signal.SIGINT)
    try:
        out, _ = p.communicate(timeout=30)
    except subprocess.TimeoutExpired:
        p.kill()
        out, _ = p.communicate()
    return out


def _ts(line):
    return datetime.strptime(line[:23], "%Y-%m-%d %H:%M:%S,%f").timestamp()


@posix_only
def test_auto_start_counts_down_before_moving():
    out = _run_main(["--sim", "--auto-start", "--start-delay", "3", "--lane", "--no-floor"], 9)
    lines = out.splitlines()
    cd = [ln for ln in lines if "Tự chạy sau 3 s" in ln]
    go = [ln for ln in lines if re.search(r"Trạng thái (St\.)?IDLE -> (SEARCH|APPROACH|FOLLOW)", ln)]
    assert cd and go, out[-3000:]
    assert _ts(go[0]) - _ts(cd[0]) >= 2.8, (cd[0], go[0])      # robot chỉ chạy sau khi đếm xong


@posix_only
def test_no_compass_does_not_warn_about_compass(tmp_path):
    import cv2
    import numpy as np
    for i in range(3):
        cv2.imwrite(str(tmp_path / f"a{i}.jpg"), np.full((480, 640, 3), 90 + 20 * i, np.uint8))
    out = _run_main(["--fake-link", "--images", str(tmp_path), "--no-compass", "--no-floor"], 8)
    assert "Tắt la bàn (--no-compass)" in out, out[-3000:]
    assert "Không đọc được la bàn" not in out and "La bàn LE COMPASS V2 chưa đọc được" not in out


def _fake_project(tmp_path, gui_ok):
    proj = tmp_path / "proj"
    (proj / "scripts").mkdir(parents=True)
    shutil.copy(ROOT / "scripts" / "tu_chay.sh", proj / "scripts" / "tu_chay.sh")
    vb = proj / ".venv" / "bin"
    vb.mkdir(parents=True)
    py = vb / "python"
    py.write_text("#!/bin/sh\nif [ \"$1\" = \"-\" ]; then cat >/dev/null; exit %d; fi\necho \"PYTHON $*\"\n"
                  % (0 if gui_ok else 1))
    py.chmod(0o755)
    return proj


@posix_only
@pytest.mark.parametrize("gui_ok", [True, False])
def test_service_run_picks_screen_or_headless(tmp_path, gui_ok):
    proj = _fake_project(tmp_path, gui_ok)
    env = dict(os.environ, TU_CHAY_CHO_ARDUINO="1", TU_CHAY_CHO_MAN_HINH="1")
    r = subprocess.run([BASH, str(proj / "scripts" / "tu_chay.sh"), "_run", "--auto-start", "--start-delay", "10"],
                       capture_output=True, text=True, env=env, timeout=60)
    assert r.returncode == 0, r.stderr
    has_screen = any(Path(f"/run/user/{os.getuid()}").glob("wayland-*")) or Path("/tmp/.X11-unix/X0").exists()
    if gui_ok and has_screen:
        assert "PYTHON main.py --fullscreen --auto-start --start-delay 10" in r.stdout
    else:
        assert "PYTHON main.py --no-gui --auto-start --start-delay 10" in r.stdout
        assert "chạy không màn hình" in r.stdout


def test_service_defaults_auto_start_with_countdown():
    s = (ROOT / "scripts" / "tu_chay.sh").read_text(encoding="utf-8")
    m = re.search(r'^DEFAULT_ARGS="([^"]+)"', s, re.M)
    assert m and "--auto-start" in m.group(1) and "--start-delay 10" in m.group(1)
    assert "--lane" in m.group(1) and "--no-compass" in m.group(1) and "--no-floor" not in m.group(1)
    assert "ExecStart=/bin/bash $DIR/scripts/tu_chay.sh _run $ARGS" in s
