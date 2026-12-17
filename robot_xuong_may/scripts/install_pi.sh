#!/usr/bin/env bash
# =====================================================================
#  CÀI ĐẶT TRÊN RASPBERRY PI 4 (Raspberry Pi OS Bookworm 64-bit)
#  Chạy trong thư mục dự án:   bash scripts/install_pi.sh
#
#  Môi trường ảo .venv tạo với --system-site-packages để DÙNG CHUNG các gói của hệ thống:
#    numpy, opencv, pillow, picamera2 (cài bằng apt – khớp với nhau, không bị lỗi numpy 2.x)
#  Các gói còn lại (pyserial, onnxruntime, ...) cài bằng pip vào .venv: requirements-pi.txt
# =====================================================================
set -euo pipefail
cd "$(dirname "$0")/.."

echo "[1/7] Gói hệ thống: camera, OpenCV, numpy, font tiếng Việt, I2C ..."
sudo apt update
sudo apt install -y python3-venv python3-pip python3-picamera2 python3-libcamera \
                    python3-numpy python3-opencv python3-pil python3-gpiozero \
                    fonts-dejavu-core i2c-tools git

echo "[2/7] Bật I2C (LCD 16x2 nếu có; con quay MPU-6050 nối Arduino nên không cần) ..."
sudo raspi-config nonint do_i2c 0 || true

echo "[3/7] Quyền truy cập cổng serial / I2C / GPIO / camera ..."
sudo usermod -aG dialout,i2c,gpio,video "$USER" || true

echo "[4/7] Môi trường ảo Python .venv (dùng chung numpy/opencv/picamera2 của hệ thống) ..."
if [ -d .venv ] && [ ! -x .venv/bin/python ]; then
  echo "    .venv hỏng hoặc chép từ Windows -> xóa và tạo lại"
  rm -rf .venv
fi
python3 -m venv --system-site-packages .venv
# shellcheck disable=SC1091
source .venv/bin/activate
pip install -U pip wheel
# Khóa numpy đúng bản của hệ thống (Bookworm: 1.x, Trixie: 2.x) để pip không cài bản khác làm hỏng picamera2
/usr/bin/python3 -c "import numpy; print('numpy==' + numpy.__version__)" > .venv/constraints.txt
echo "    giữ $(cat .venv/constraints.txt) của hệ thống"
pip install -r requirements-pi.txt -c .venv/constraints.txt

echo "[5/7] Kiểm tra thư viện ..."
python - <<'PY'
import cv2, numpy, onnxruntime, serial
print(f"    OpenCV {cv2.__version__} | numpy {numpy.__version__} | onnxruntime {onnxruntime.__version__}")
try:
    import picamera2  # noqa: F401
    print("    picamera2: OK (Camera Module 2)")
except Exception as exc:  # webcam USB vẫn chạy được bằng OpenCV
    print(f"    picamera2: KHÔNG dùng được ({exc}) – chỉ dùng được webcam USB")
PY

echo "[6/7] arduino-cli + core AVR (để nạp Arduino ngay trên Pi; cần Internet) ..."
python flash_arduino.py --install-cli --compile-only || echo "    !! Bỏ qua: chưa tải được arduino-cli (vẫn nạp Arduino bằng laptop được)"

echo "[7/7] Kiểm thử phần mềm ..."
python -m pytest -q || echo "    !! Có kiểm thử lỗi – chụp màn hình gửi người viết code"

echo
echo "XONG. Đăng xuất / đăng nhập lại (hoặc khởi động lại Pi) để nhận quyền nhóm mới. Mỗi lần mở Terminal:"
echo "  cd $(pwd)"
echo "  source .venv/bin/activate"
echo "  python main.py --fullscreen      # chạy robot"
