#!/usr/bin/env bash
# =============================================================================
#  TỰ CHẠY KHI BẬT NGUỒN – bật aptomat -> Pi khởi động -> robot tự chạy lộ trình,
#  không cần gõ lệnh. Chạy trên Raspberry Pi (cần mật khẩu sudo 1 lần khi bật / tắt).
#
#    bash scripts/tu_chay.sh bat [tùy chọn main.py thêm]  bật tự chạy (từ lần bật nguồn sau)
#    bash scripts/tu_chay.sh chay       chạy robot NGAY bây giờ (giống vừa bật nguồn)
#    bash scripts/tu_chay.sh dung       dừng robot ngay (lần bật nguồn sau vẫn tự chạy)
#    bash scripts/tu_chay.sh tat        tắt hẳn tự chạy (để thử động cơ / nạp firmware)
#    bash scripts/tu_chay.sh log        xem robot đang làm gì (Ctrl+C để thoát xem, robot vẫn chạy)
#    bash scripts/tu_chay.sh trangthai  đang bật / tắt, đang chạy hay không
#
#  Mặc định chạy: main.py --auto-start --start-delay 10 --no-compass --speed 0.6 --lane --web 8000
#  (CÓ dò vật cản bằng camera: vật trong làn đường trước robot -> DỪNG chờ, dọn xong tự chạy tiếp;
#   báo vật cản giả liên tục thì tắt dò: bash scripts/tu_chay.sh bat --no-floor)
#  + tự hiện toàn màn hình nếu Pi có màn hình (không có thì vẫn chạy, xem qua http://<IP Pi>:8000)
#  Thêm tùy chọn, ví dụ:  bash scripts/tu_chay.sh bat --no-floor --lane-side trai
# =============================================================================
set -euo pipefail

SVC=robot-tu-chay
UNIT=/etc/systemd/system/$SVC.service
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ME="${SUDO_USER:-$(id -un)}"        # lỡ chạy bằng sudo vẫn dùng tài khoản thường
DEFAULT_ARGS="--auto-start --start-delay 10 --no-compass --speed 0.6 --lane --web 8000"

cmd="${1:-trangthai}"
[ $# -gt 0 ] && shift

need_unit() {
    if [ ! -f "$UNIT" ]; then
        echo "Chưa bật tự chạy. Bật bằng: bash scripts/tu_chay.sh bat"
        exit 1
    fi
}

case "$cmd" in
    bat)
        if [ ! -x "$DIR/.venv/bin/python" ]; then
            echo "Không thấy $DIR/.venv/bin/python – chạy cài đặt trước: bash scripts/install_pi.sh"
            exit 1
        fi
        ARGS="$DEFAULT_ARGS${*:+ $*}"
        echo "Cài dịch vụ $SVC (cần mật khẩu sudo):"
        echo "  thư mục : $DIR"
        echo "  lệnh    : .venv/bin/python main.py $ARGS"
        sudo tee "$UNIT" >/dev/null <<EOF
[Unit]
Description=Robot thu gom vai vun - tu chay khi bat nguon

[Service]
Type=simple
User=$ME
WorkingDirectory=$DIR
Environment=PYTHONUNBUFFERED=1
# _run: chờ Arduino + màn hình desktop, thử mở cửa sổ (không được thì chạy không màn hình), rồi chạy main.py
ExecStart=/bin/bash $DIR/scripts/tu_chay.sh _run $ARGS
# lỗi (vd chưa thấy Arduino) -> thử lại sau 5 s
Restart=on-failure
RestartSec=5
# dừng bằng Ctrl+C mềm để chương trình kịp gửi lệnh DỪNG bánh cho Arduino
KillSignal=SIGINT
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
EOF
        sudo systemctl daemon-reload
        sudo systemctl enable "$SVC" >/dev/null 2>&1
        echo
        echo "ĐÃ BẬT TỰ CHẠY. Từ lần bật nguồn sau: bật aptomat -> Pi khởi động ~40–60 s"
        echo "  -> màn hình đếm ngược 'ROBOT TỰ CHẠY SAU 10 GIÂY' -> robot tự đi trạm 1 -> 2 -> 3."
        echo "  - Đặt robot đúng vị trí xuất phát TRƯỚC khi bật aptomat."
        echo "  - Dừng khẩn: tắt aptomat."
        echo "  - Muốn thử động cơ, nạp firmware: bash scripts/tu_chay.sh dung   (hoặc tat để tắt hẳn)"
        echo "  - Chạy ngay không cần khởi động lại Pi: bash scripts/tu_chay.sh chay"
        ;;
    chay)
        need_unit
        sudo systemctl restart "$SVC"
        echo "Robot sẽ tự đi sau khoảng 15–20 s. Xem nó đang làm gì: bash scripts/tu_chay.sh log"
        ;;
    _run)
        # Dịch vụ systemd gọi (không chạy tay). Chờ Arduino tối đa 30 s, màn hình desktop tối đa 45 s.
        cd "$DIR"
        for i in $(seq 1 "${TU_CHAY_CHO_ARDUINO:-30}"); do ls /dev/ttyACM* /dev/ttyUSB* >/dev/null 2>&1 && break; sleep 1; done
        ls /dev/ttyACM* /dev/ttyUSB* >/dev/null 2>&1 || echo "Chưa thấy Arduino sau 30 s – vẫn chạy (chương trình tự thử lại)"
        RT="/run/user/$(id -u)"
        for i in $(seq 1 "${TU_CHAY_CHO_MAN_HINH:-45}"); do
            ls "$RT"/wayland-* /tmp/.X11-unix/X0 >/dev/null 2>&1 && break
            sleep 1
        done
        GUI="--no-gui"
        if ls "$RT"/wayland-* /tmp/.X11-unix/X0 >/dev/null 2>&1; then
            sleep 3                     # desktop vừa lên: chờ thêm chút cho ổn định
            if timeout 25 "$DIR/.venv/bin/python" - <<'PY' >/dev/null 2>&1
import sys
sys.path.insert(0, ".")
from robot.display import find_display
if not find_display():
    sys.exit(1)
import cv2
cv2.namedWindow("kiem_tra_man_hinh", cv2.WINDOW_NORMAL)
cv2.waitKey(200)
cv2.destroyAllWindows()
PY
            then
                GUI="--fullscreen"
            fi
        fi
        if [ "$GUI" = "--fullscreen" ]; then
            echo "Có màn hình -> hiện toàn màn hình"
        else
            echo "Không mở được màn hình -> chạy không màn hình (xem qua trình duyệt: http://$(hostname -I | awk '{print $1}'):8000)"
        fi
        exec "$DIR/.venv/bin/python" main.py $GUI "$@"
        ;;
    dung)
        need_unit
        sudo systemctl stop "$SVC"
        echo "Đã dừng robot. Lần bật nguồn sau vẫn tự chạy (tắt hẳn: bash scripts/tu_chay.sh tat)."
        ;;
    tat)
        if [ -f "$UNIT" ]; then
            sudo systemctl disable --now "$SVC" >/dev/null 2>&1 || true
            sudo rm -f "$UNIT"
            sudo systemctl daemon-reload
        fi
        echo "Đã TẮT tự chạy. Bật nguồn robot sẽ đứng yên; chạy tay bằng lệnh main.py như cũ."
        ;;
    log)
        need_unit
        echo "Ctrl+C để thoát xem (robot vẫn chạy)."
        exec journalctl -u "$SVC" -f -n 30 -o cat
        ;;
    trangthai)
        if [ ! -f "$UNIT" ]; then
            echo "Tự chạy khi bật nguồn: TẮT"
            exit 0
        fi
        en=$(systemctl is-enabled "$SVC" 2>/dev/null || true)
        act=$(systemctl is-active "$SVC" 2>/dev/null || true)
        echo "Tự chạy khi bật nguồn: $([ "$en" = enabled ] && echo BẬT || echo TẮT)"
        echo "Robot đang chạy      : $([ "$act" = active ] && echo CÓ || echo KHÔNG) ($act)"
        echo "Lệnh                 : $(sed -n 's/^ExecStart=//p' "$UNIT")"
        echo "--- 10 dòng gần nhất ---"
        journalctl -u "$SVC" -n 10 -o cat --no-pager 2>/dev/null || true
        ;;
    *)
        sed -n '2,16p' "$0"
        exit 1
        ;;
esac
