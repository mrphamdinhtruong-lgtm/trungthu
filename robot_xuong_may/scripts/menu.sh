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

co_man_hinh() { [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; }

can_man_hinh() {
  echo "!! Mục này mở CỬA SỔ HÌNH nên phải chạy trên MÀN HÌNH Pi:"
  echo "   Screen sharing -> bấm đúp biểu tượng ROBOT MENU trên màn hình nền."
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
  echo "   0) Thoát"
  echo "--------------------------------------------------------------"
  read -r -p "   Gõ SỐ rồi nhấn Enter: " chon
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
      read -r -p "Gõ  c  rồi Enter để nạp (Enter không để hủy): " xac_nhan
      if [ "$xac_nhan" = "c" ] || [ "$xac_nhan" = "C" ]; then
        python flash_arduino.py && echo && echo "=> Nạp xong. Chọn mục 5 để xem thông tin Arduino."
      else
        echo "Đã hủy."
      fi
      ;;
    9) chan_doan_usb ;;
    0|q|Q) exit 0 ;;
    *) echo "Chưa có mục '$chon' – gõ một số từ 0 đến 9." ;;
  esac
  echo
  read -r -p "Nhấn Enter để quay lại menu..." _
done
