#!/usr/bin/env bash
# =====================================================================
#  CHẠY ĐẾN 3 TRẠM – xem camera (có khung nhận diện) trên màn hình, dừng đúng cạnh từng trạm
#
#   bash scripts/chay_tram.sh                     # cập nhật -> hiệu chỉnh (nếu chưa có) -> chạy
#   bash scripts/chay_tram.sh hieu-chinh          # ĐO LẠI cả 2 hiệu chỉnh rồi chạy (đổi tải / đổi sàn)
#   bash scripts/chay_tram.sh --lane-offset 0.5   # tham số thêm cho main.py (vd gạch 50 cm)
#
#  Màn hình: màn HDMI cắm vào Pi, hoặc Raspberry Pi Connect -> Screen sharing (gõ lệnh ở remote shell
#  vẫn được: phần mềm tự mở cửa sổ trên desktop của Pi). Không có màn hình robot vẫn chạy, chỉ không xem.
# =====================================================================
set -u
DIR="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
cd "$DIR" || exit 1
PY="${PY:-.venv/bin/python}"
THU="${CHAY_TRAM_THU:-}"            # =1: chỉ in lệnh, không chạy (kiểm thử)

chay() {                             # chạy 1 lệnh (hoặc chỉ in khi thử)
  echo "  \$ $*"
  if [ -n "$THU" ]; then return 0; fi
  "$@"
}

hoi() {                              # hoi "câu hỏi" -> 0 nếu gõ c / Enter (mặc định có)
  local tl
  read -r -p "$1 [c/k] (Enter = c): " tl || tl="k"
  tl="${tl//$'\e'?/}"; tl="${tl//[[:space:][:cntrl:]]/}"
  case "$tl" in ""|c|C|co|có|y|Y) return 0 ;; *) return 1 ;; esac
}

if [ ! -x "$PY" ] && [ -z "$THU" ]; then
  echo "Chưa cài đặt phần mềm. Chạy trước:  bash scripts/install_pi.sh"; exit 1
fi

LAI=""
if [ "${1:-}" = "hieu-chinh" ]; then LAI=1; shift; fi

echo "=================== CHẠY ĐẾN 3 TRẠM ==================="
echo "[1] Cập nhật code"
if [ -z "$THU" ]; then git pull -q || echo "   !! Không cập nhật được (mất mạng?) – chạy bản đang có."; fi
echo "   Bản code: $(git log --oneline -1 2>/dev/null)"

echo "[2] Nguồn Pi"
t=$(vcgencmd get_throttled 2>/dev/null || echo "throttled=?")
echo "   $t"
if [ "$t" != "throttled=0x0" ] && [ "$t" != "throttled=?" ]; then
  echo "   !! Pi đang / đã từng THIẾU ĐIỆN – kiểm tra mạch hạ áp 5 V trước khi chạy."
  hoi "   Vẫn chạy tiếp?" || exit 1
fi

echo "[3] Màn hình"
# gõ từ remote shell: trỏ về desktop của Pi (để cửa sổ camera hiện trên màn HDMI / Screen sharing)
eval "$("$PY" - 2>/dev/null <<'EOF' | grep '^export [A-Z_]*='
import os, shlex
from robot.display import find_display
e = dict(os.environ)
find_display(e)
for k in ("XDG_RUNTIME_DIR", "WAYLAND_DISPLAY", "DISPLAY"):
    if e.get(k) and e.get(k) != os.environ.get(k):
        print(f"export {k}={shlex.quote(e[k])}")
EOF
)"
if [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
  echo "   Có màn hình (${WAYLAND_DISPLAY:-}${WAYLAND_DISPLAY:+ }${DISPLAY:-}) – camera + khung nhận diện hiện kín màn hình."
else
  echo "   !! KHÔNG thấy màn hình: Pi chưa vào desktop (cắm màn HDMI trước khi bật Pi, hoặc mở"
  echo "      Raspberry Pi Connect -> Screen sharing). Robot vẫn chạy được, chỉ không xem camera."
  hoi "   Vẫn chạy tiếp?" || exit 1
fi

echo "[4] Hiệu chỉnh (để dừng ĐÚNG cạnh trạm)"
read -r CO_QD CO_CAM <<<"$("$PY" - <<'EOF' 2>/dev/null
import os
from robot import config as cfg
from robot.calib import calib_path, load
d = load(calib_path(cfg, os.getcwd()))
print("co" if "odom_scale" in d else "chua", "co" if d.get("marker_h_m") else "chua")
EOF
)"
CO_QD="${CO_QD:-chua}"; CO_CAM="${CO_CAM:-chua}"
echo "   Quãng đường encoder: $CO_QD   |   Khoảng cách camera: $CO_CAM"
if [ -n "$LAI" ] || [ "$CO_QD" != "co" ]; then
  echo
  echo "   [4a] ĐO QUÃNG ĐƯỜNG: robot chở ĐÚNG tải, đặt trên sàn khô, phía trước trống 1,5 m."
  echo "        Dán băng dính ngay MÉP TRƯỚC bánh trước. Robot đi 1 m rồi phanh -> đo bằng thước, nhập số cm."
  if hoi "        Đo bây giờ?"; then chay "$PY" tools/motor_test.py di --dai 1.0; fi
fi
if [ -n "$LAI" ] || [ "$CO_CAM" != "co" ]; then
  echo
  echo "   [4b] ĐO KHOẢNG CÁCH CAMERA: đặt robot THẲNG trước trụ 1 (trụ ở giữa ảnh),"
  echo "        mặt kính camera cách MẶT GIẤY SỐ đúng 1,00 m. Giữ yên, không che camera."
  if hoi "        Đã đặt xong, đo bây giờ?"; then chay "$PY" training/test_model.py --hieu-chinh 1.0; fi
fi

echo
echo "[5] KHOẢNG CÁCH GIỮA CÁC TRỤ (đo bằng thước – để robot dừng ĐÚNG trụ kể cả khi camera chưa nhận ra)"
echo "   Đo dọc theo đường ron, đơn vị mét:"
echo "     a) từ MẶT KÍNH CAMERA (robot ở vạch xuất phát) tới TÂM trụ 1"
echo "     b) từ tâm trụ 1 tới tâm trụ 2       c) từ tâm trụ 2 tới tâm trụ 3"
CU=$("$PY" - 2>/dev/null <<'PYEOF'
import os
from robot import config as cfg
from robot.calib import calib_path, load
print(load(calib_path(cfg, os.getcwd())).get("tram_cach", ""))
PYEOF
)
case "$CU" in *[!0-9.,]*) CU="" ;; esac       # chỉ nhận dạng 1.5,1.4,1.4
if [ -n "$CU" ]; then
  read -r -p "   Gõ 3 số a b c (vd 1.5 1.4 1.4) – Enter = dùng lần trước ($CU): " TC || TC=""
  TC="${TC:-$CU}"
else
  read -r -p "   Gõ 3 số a b c (vd 1.5 1.4 1.4) – Enter = bỏ qua (chỉ dừng khi camera nhận ra): " TC || TC=""
fi
TC="${TC//$'\e'?/}"
TC="$(printf '%s' "$TC" | tr -s '[:space:]' ' ' | sed 's/^ //; s/ $//')"
THEM=()
if [ -n "$TC" ]; then
  KT=$("$PY" -c "import sys, main; print(','.join(f'{v:g}' for v in main.parse_plan(sys.argv[1], 3)))" "$TC" 2>&1)
  if [ -n "$KT" ] && [[ "$KT" =~ ^[0-9.]+,[0-9.]+,[0-9.]+$ ]]; then
    THEM=(--tram-cach "$KT")
    echo "   Dùng: camera→trụ 1, trụ 1→2, trụ 2→3 = $KT m"
    if [ -z "$THU" ]; then
      "$PY" - "$KT" >/dev/null 2>&1 <<'PYEOF'
import os, sys
from robot import config as cfg
from robot.calib import calib_path, save
save(calib_path(cfg, os.getcwd()), {"tram_cach": sys.argv[1]})
PYEOF
    fi
  else
    echo "   !! '$TC' không hợp lệ (${KT##*: }) – chạy KHÔNG có khoảng cách (chỉ dừng khi camera nhận ra)."
  fi
fi

echo
echo "[6] ĐẶT ROBOT Ở VỊ TRÍ XUẤT PHÁT"
echo "   - 3 trụ thẳng hàng trên 1 đường ron gạch, trụ 1 ở gần nhất, mặt giấy số quay về phía robot."
echo "   - TÂM robot trên đường ron bên TRÁI cách đường trụ 1 viên gạch (40 cm), cạnh xe song song đường ron."
echo "   - Tải buộc chặt, KHÔNG đè lên pin, không che camera."
echo "   Robot đi thẳng, dừng khi trụ ngang giữa thân xe (cách bên phải 40 cm), chờ 15 s, đi tiếp."
echo "   DỪNG KHẨN: Ctrl+C ở đây (Arduino tự phanh trong 0,5 s khi mất lệnh từ Pi). Công tắc nguồn chung chỉ"
echo "   gạt khi thật nguy hiểm – gạt là Pi mất điện đột ngột (dễ hỏng file như lần trước)."
read -r -p ">> Nhấn Enter là robot CHẠY NGAY..." _ || true
chay "$PY" main.py --fullscreen --auto-start --no-compass --speed 0.6 --lane --no-floor "${THEM[@]}" "$@"

echo
echo "================= XONG ================="
echo "Tắt máy: gõ  sudo poweroff , chờ đèn xanh trên Pi tắt hẳn rồi mới gạt công tắc nguồn."
echo "Đo giúp ở MỖI trạm rồi gửi người viết code:"
echo "  1) Robot dừng TRƯỚC hay QUÁ trụ bao nhiêu cm (từ tâm trụ tới vạch giữa thân xe)"
echo "  2) Khoảng cách NGANG từ tâm trụ tới tâm robot (đúng: 40 cm)"
echo "Lệch đều 1 phía mọi trạm -> đo lại khoảng cách ở bước [5] hoặc:  bash scripts/chay_tram.sh hieu-chinh"
