#!/usr/bin/env bash
# =====================================================================
#  MENU ROBOT – chọn việc bằng SỐ, không cần gõ lệnh dài
#  Mở:  bấm đúp biểu tượng "ROBOT MENU" trên màn hình nền Pi
#       (hoặc trong Terminal:  bash ~/trungthu/robot_xuong_may/scripts/menu.sh)
#  Tạo biểu tượng (1 lần):  bash scripts/tao_bieu_tuong.sh
# =====================================================================
DIR="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
cd "$DIR" || exit 1

if [ ! -x .venv/bin/python ]; then
  echo "Chưa cài đặt phần mềm. Chạy trước:  bash scripts/install_pi.sh"
  read -r -p "Nhấn Enter để đóng..." _
  exit 1
fi
# shellcheck disable=SC1091
source .venv/bin/activate

lam_sach() {   # bỏ phím lạ lẫn vào ô gõ (vd ^[S khi bấm Windows+Shift+S chụp màn hình lúc chuột ở màn hình Pi) + dấu cách
  local s="$1"
  s="${s//$'\e'?/}"
  s="${s//[[:space:][:cntrl:]]/}"
  printf '%s' "$s"
}

tim_man_hinh() {   # gõ từ remote shell (Pi Connect / SSH): trỏ về desktop của Pi nếu đang chạy
  [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ] && return 0
  eval "$(python - 2>/dev/null <<'EOF' | grep '^export [A-Z_]*='
import os, shlex
from robot.display import find_display
e = dict(os.environ)
find_display(e)
for k in ("XDG_RUNTIME_DIR", "WAYLAND_DISPLAY", "DISPLAY"):
    if e.get(k) and e.get(k) != os.environ.get(k):
        print(f"export {k}={shlex.quote(e[k])}")
EOF
)"
}

co_man_hinh() { tim_man_hinh; [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; }

can_man_hinh() {
  echo "!! Mục này mở CỬA SỔ HÌNH nhưng Pi chưa vào màn hình desktop:"
  echo "   cắm màn HDMI rồi khởi động lại Pi, hoặc mở Raspberry Pi Connect -> Screen sharing."
}

kiem_tra_nguon() {
  local out val
  if ! out=$(vcgencmd get_throttled 2>/dev/null); then
    echo "Không đọc được (máy này không phải Raspberry Pi?)"
    return
  fi
  val=$(( ${out#*=} ))
  echo "  $out"
  vcgencmd measure_temp 2>/dev/null | sed 's/^/  Nhiệt độ CPU: /'
  if (( val == 0 )); then
    echo "  => TỐT: nguồn ổn định, chưa từng thiếu điện từ lúc bật máy."
    return
  fi
  (( val & 0x1 ))     && echo "  !! ĐANG THIẾU ĐIỆN ngay lúc này"
  (( val & 0x4 ))     && echo "  !! Pi ĐANG bị giảm tốc độ"
  (( val & 0x8 ))     && echo "  !! ĐANG nóng quá mức"
  (( val & 0x10000 )) && echo "  !  Đã TỪNG thiếu điện từ lúc bật máy"
  (( val & 0x40000 )) && echo "  !  Đã TỪNG bị giảm tốc độ"
  (( val & 0x80000 )) && echo "  !  Đã TỪNG nóng quá mức"
  if (( val & 0x10001 )); then
    echo "  => Thay nguồn 5,1 V – 3 A chính hãng (hoặc mạch hạ áp 5,1–5,2 V, từ 5 A) + dây USB-C ngắn, to."
  fi
}

chan_doan_usb() {
  echo "--- 1. Thiết bị USB đang cắm (lsusb) ---"
  lsusb 2>/dev/null || echo "  (không có lệnh lsusb)"
  echo
  echo "--- 2. Cổng serial (Arduino) ---"
  python -c "from robot.serial_link import describe_ports; print(describe_ports())"
  echo
  echo "--- 3. Quyền dùng cổng serial (cần nhóm dialout) ---"
  if id -nG | grep -qw dialout; then echo "  OK: $(id -un) thuộc nhóm dialout"; else
    echo "  !! $(id -un) CHƯA thuộc nhóm dialout -> chạy lại scripts/install_pi.sh rồi khởi động lại Pi"; fi
  echo
  echo "--- 4. Dịch vụ ModemManager (có thể chiếm cổng ttyACM khi vừa cắm) ---"
  echo "  $(systemctl is-active ModemManager 2>/dev/null || true)  (active = đang chạy; inactive/unknown = không có)"
  echo
  echo "--- 5. Nhật ký USB / điện áp gần nhất của Linux ---"
  local pat="usb [0-9]|cdc_acm|ttyACM|ttyUSB|ch341|volt|disconnect" log
  log=$(journalctl -k -b --no-pager -n 600 2>/dev/null | grep -iE "$pat" | tail -n 25)
  [ -n "$log" ] || log=$(dmesg 2>/dev/null | grep -iE "$pat" | tail -n 25)
  if [ -n "$log" ]; then echo "$log"; else echo "  (không đọc được nhật ký – cần quyền: sudo dmesg | tail -40)"; fi
  echo
  echo "--- 6. Nguồn điện ---"
  kiem_tra_nguon
}

xac_nhan_quay() {    # $1 = lời nhắc an toàn; trả về 0 nếu người dùng gõ c
  echo "!! $1"
  read -r -p "Gõ  c  rồi Enter để chạy (Enter không để hủy): " xn
  xn=$(lam_sach "$xn")
  if [ "$xn" = "c" ] || [ "$xn" = "C" ]; then return 0; fi
  echo "Đã hủy."
  return 1
}

nhac_rut_la_ban() {
  if grep -q "^LE_COMPASS_ENABLE = True" robot/config.py 2>/dev/null; then
    echo "!! Xong việc với la bàn: chọn mục 8 ở menu chính để nạp lại FIRMWARE ROBOT."
    echo "   GIỮ NGUYÊN dây la bàn (firmware robot đọc la bàn qua A4/A5)."
  else
    echo "!! Xong việc với la bàn: RÚT cáp USB Arduino, RÚT dây TX la bàn khỏi A4,"
    echo "   rồi cắm lại USB và chọn mục 8 ở menu chính để nạp lại FIRMWARE ROBOT."
  fi
}

do_la_ban() {   # LE COMPASS V2 = module UART (GND, +5V, TX, RX) – đo baud + khung dữ liệu, KHÔNG đoán giao thức
  echo "ĐO TÍN HIỆU LA BÀN LE COMPASS V2 (chưa có tài liệu giao thức) – bánh KHÔNG quay."
  echo "Arduino sẽ chạy BẢN CHẨN ĐOÁN: mọi chân L298N = LOW, chỉ đọc chân A4, không gửi gì tới la bàn."
  echo
  echo "Đấu dây – RÚT cáp USB Arduino trước khi đấu, CHỈ 3 dây:"
  echo "   La bàn GND -> Arduino GND"
  echo "   La bàn +5V -> Arduino 5V"
  echo "   La bàn TX  -> điện trở 1 kΩ -> Arduino A4"
  echo "   La bàn RX  -> KHÔNG NỐI (chưa xác minh mức điện áp chân này)"
  echo "   KHÔNG nối vào A5, D0, D1; KHÔNG nối dây la bàn nào vào Raspberry Pi."
  echo "!! Firmware robot hiện tại dùng A4/A5 làm I2C -> chỉ nối TX vào A4 SAU KHI đã nạp bản chẩn đoán."
  echo
  echo "   c     = nạp BẢN CHẨN ĐOÁN vào Arduino (dây TX chưa nối), rồi hướng dẫn nối dây và đo"
  echo "   d     = chỉ đo (Arduino đã có bản chẩn đoán, dây đã nối)"
  echo "   Enter = hủy"
  read -r -p "Gõ c, d hoặc Enter: " lb
  lb=$(lam_sach "$lb")
  case "$lb" in
    c|C)
      python flash_arduino.py --sniffer || { echo "Nạp bản chẩn đoán KHÔNG thành công – chưa nối dây la bàn."; return; }
      echo
      echo "Nạp xong. Bây giờ: RÚT cáp USB Arduino -> đấu 3 dây như trên -> cắm lại USB."
      read -r -p "Làm xong thì nhấn Enter để đo (gõ h rồi Enter để hủy): " lb2
      lb2=$(lam_sach "$lb2")
      if [ "$lb2" = "h" ] || [ "$lb2" = "H" ]; then echo "Đã hủy."; nhac_rut_la_ban; return; fi
      python tools/le_compass_probe.py
      ;;
    d|D) python tools/le_compass_probe.py ;;
    *) echo "Đã hủy."; return ;;
  esac
  echo
  nhac_rut_la_ban
}

menu_phan_cung() {   # Phần 6 – thử phần cứng (tools/motor_test.py)
  while true; do
    clear
    echo "=============================================================="
    echo "   THỬ PHẦN CỨNG (Phần 6) – Arduino cắm USB vào Pi"
    echo "=============================================================="
    echo "   1) La bàn LE COMPASS V2: đo tín hiệu TX ở A4 (bánh KHÔNG quay)"
    echo "   2) Encoder: quay TAY 1 bánh đúng 10 vòng (bánh KHÔNG quay bằng điện)"
    echo "   3) Chiều quay từng bánh            – BÁNH QUAY, phải KÊ ROBOT LÊN"
    echo "   4) Thử con lăn mecanum trên sàn    – robot CHẠY chậm, trống 1 m"
    echo "   5) Nhận dạng động cơ (~1 phút)     – BÁNH QUAY, phải KÊ ROBOT LÊN"
    echo "   6) So sánh PI / SAC / SAC+DOB      – BÁNH QUAY, phải KÊ ROBOT LÊN"
    echo "   0) Quay lại menu chính"
    echo "--------------------------------------------------------------"
    read -r -p "   Gõ SỐ rồi nhấn Enter: " pc
    pc=$(lam_sach "$pc")
    echo
    case "$pc" in
      1) do_la_ban ;;
      2)
        read -r -p "Bánh số mấy? 1=trước-trái 2=trước-phải 3=sau-trái 4=sau-phải: " b
        b=$(lam_sach "$b")
        case "$b" in
          1|2|3|4) python tools/motor_test.py count --wheel $((b - 1)) --turns 10 ;;
          *) echo "Chỉ gõ 1, 2, 3 hoặc 4." ;;
        esac
        ;;
      3) xac_nhan_quay "Bật pin động cơ, KÊ ROBOT LÊN cho 4 bánh không chạm sàn." \
           && python tools/motor_test.py dir ;;
      4) xac_nhan_quay "Đặt robot trên sàn, xung quanh trống 1 m, tay sẵn sàng tắt pin." \
           && python tools/motor_test.py pattern ;;
      5) xac_nhan_quay "Bật pin động cơ, KÊ ROBOT LÊN cho 4 bánh không chạm sàn." \
           && python tools/motor_test.py ident ;;
      6) xac_nhan_quay "Bật pin động cơ, KÊ ROBOT LÊN cho 4 bánh không chạm sàn." \
           && python tools/motor_test.py step --modes 0 1 2 ;;
      0|q|Q) return ;;
      *) echo "Chưa có mục '$pc' – gõ một số từ 0 đến 6." ;;
    esac
    echo
    read -r -p "Nhấn Enter để quay lại..." _
  done
}

while true; do
  clear
  echo "=============================================================="
  echo "   ROBOT THU GOM VẢI VỤN – MENU            (thư mục: $DIR)"
  echo "=============================================================="
  echo "   1) Cập nhật code mới nhất từ GitHub"
  echo "   2) Thử camera: đọc 30 khung hình, lưu ảnh bai1_khung_cuoi.jpg"
  echo "   3) Xem camera TRỰC TIẾP (cửa sổ hình – nhấn Esc để đóng)"
  echo "   4) Kiểm tra nguồn điện & nhiệt độ Pi"
  echo "   5) Kiểm tra Arduino qua USB (chỉ đọc thông số, KHÔNG quay bánh)"
  echo "   6) Kiểm thử phần mềm (2–3 phút)"
  echo "   7) Chạy thử giao diện robot ở chế độ MÔ PHỎNG (không cần phần cứng)"
  echo "   8) NẠP FIRMWARE cho Arduino (Arduino mới / sau khi đổi cấu hình)"
  echo "   9) Chẩn đoán USB / Arduino (khi mục 5 hoặc 8 báo lỗi) – chụp màn hình gửi người viết code"
  echo "  10) THỬ PHẦN CỨNG – Phần 6: la bàn, encoder, chiều quay bánh, SAC-DOB"
  echo "  11) CHẠY ROBOT THẬT (giao diện – cần màn hình Pi / Screen sharing)"
  echo "  12) Thử mô hình YOLO bằng camera robot (in tên trạm + khoảng cách, Ctrl+C để dừng)"
  echo "  13) CHẠY ĐẾN 3 TRẠM: hiệu chỉnh (nếu chưa) + đi thẳng dừng cạnh từng trạm, xem camera trên màn hình"
  echo "   0) Thoát"
  echo "--------------------------------------------------------------"
  read -r -p "   Gõ SỐ rồi nhấn Enter: " chon
  chon=$(lam_sach "$chon")
  echo
  case "$chon" in
    1)
      if git pull; then
        echo; echo "Đã cập nhật xong."
        read -r -p "Nhấn Enter để quay lại menu..." _
        exec bash "$DIR/scripts/menu.sh"          # mở lại menu bản mới
      fi
      ;;
    2) python examples/01_xem_camera.py --frames 30 ;;
    3) if co_man_hinh; then python examples/01_xem_camera.py; else can_man_hinh; fi ;;
    4) kiem_tra_nguon ;;
    5) python tools/motor_test.py params ;;
    6) python -m pytest -q ;;
    7) if co_man_hinh; then python main.py --sim; else can_man_hinh; fi ;;
    8)
      echo "Nạp firmware cho Arduino UNO đang cắm USB vào Pi (biên dịch + nạp + kiểm tra, khoảng 1 phút)."
      echo "Tắt robot / các mục khác đang dùng Arduino trước khi nạp."
      echo "Dây la bàn LE COMPASS V2 ở A4/A5: GIỮ NGUYÊN (firmware robot đọc la bàn qua A4/A5). Công tắc động cơ để TẮT."
      read -r -p "Gõ  c  rồi Enter để nạp (Enter không để hủy): " xac_nhan
      xac_nhan=$(lam_sach "$xac_nhan")
      if [ "$xac_nhan" = "c" ] || [ "$xac_nhan" = "C" ]; then
        python flash_arduino.py && echo && echo "=> Nạp xong. Chọn mục 5 để xem thông tin Arduino."
      else
        echo "Đã hủy."
      fi
      ;;
    9) chan_doan_usb ;;
    10) menu_phan_cung; continue ;;
    11) if co_man_hinh; then python main.py; else can_man_hinh; fi ;;
    12) python training/test_model.py ;;
    13) bash scripts/chay_tram.sh ;;
    0|q|Q) exit 0 ;;
    *) echo "Chưa có mục '$chon' – gõ một số từ 0 đến 13." ;;
  esac
  echo
  read -r -p "Nhấn Enter để quay lại menu..." _
done
