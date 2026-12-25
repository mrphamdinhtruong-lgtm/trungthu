# -*- coding: utf-8 -*-
"""
=====================================================================
 CẤU HÌNH TRUNG TÂM – ROBOT THU GOM RÁC / VẢI VỤN XƯỞNG MAY
=====================================================================
Đây là NGUỒN CẤU HÌNH DUY NHẤT của toàn bộ hệ thống:
  * Chương trình Python trên Raspberry Pi 4 (xử lý ảnh, nhiệm vụ, hiển thị)
  * Firmware Arduino UNO (bộ điều khiển tốc độ SAC-DOB cho 4 động cơ)
    -> flash_arduino.py tự sinh file firmware/robot_firmware/config_gen.h
       từ các thông số trong file này rồi biên dịch + nạp xuống Arduino.

Quy ước:
  * Thứ tự bánh xe luôn là: 0 = FL (trước-trái), 1 = FR (trước-phải),
                              2 = RL (sau-trái),   3 = RR (sau-phải)
  * Hệ trục robot: vx > 0 tiến, vy > 0 sang TRÁI, wz > 0 quay NGƯỢC chiều kim đồng hồ
  * Sau khi sửa nhóm [B] hoặc [C] phải chạy lại:  python flash_arduino.py
"""

# =====================================================================
# [A] CƠ KHÍ – BÁNH MECANUM & KHUNG XE
# =====================================================================
WHEEL_DIAMETER_M = 0.097            # Bánh mecanum 97 mm
WHEEL_RADIUS_M = WHEEL_DIAMETER_M / 2.0
HALF_WHEELBASE_M = 0.100            # Lx: 1/2 khoảng cách trục bánh trước - trục bánh sau (ĐO LẠI!)
HALF_TRACK_M = 0.115                # Ly: 1/2 khoảng cách tâm bánh trái - tâm bánh phải (ĐO LẠI!)

# Động cơ JGB37-520 12V 110 RPM có encoder Hall 2 kênh (ở đây chỉ dùng kênh A)
MOTOR_RPM_NOMINAL = 110.0           # Tốc độ không tải danh định trục ra (RPM) – dùng để chuẩn hóa
ENCODER_PPR_MOTOR = 11              # Số xung/vòng trên trục động cơ (trước hộp số)
GEAR_RATIO = 90.0                   # Tỉ số truyền hộp số (110 RPM ~ 1:90) – KIỂM TRA bằng tools/motor_test.py count
ENCODER_EDGES = 2                   # Đếm cả cạnh lên & xuống của kênh A (CHANGE) -> x2
WHEEL_RPM_LIMIT = 85.0              # Giới hạn tốc độ đặt mỗi bánh (L298N sụt áp ~2 V nên không đạt 110 RPM)
DRIVE_OPEN_LOOP = False             # DỰ PHÒNG khi encoder hỏng / nhiễu: Pi gửi lệnh VÒNG HỞ (duty) thay cho tốc độ đặt.
                                    # Robot vẫn chạy, hướng giữ bằng la bàn; tốc độ không ổn định, odometry sai.
                                    # Chỉ phía Pi – KHÔNG cần nạp lại Arduino.
OPEN_LOOP_FULL_RPM = 95.0           # RPM ứng với duty 100 % khi chạy vòng hở (ước lượng)
ODOM_SCALE = 1.0                    # Quãng đường THẬT / quãng đường encoder (bánh mecanum lún/trượt khi chở tải).
                                    # KHÔNG sửa tay: đo bằng  python tools/motor_test.py di --dai 1.0  -> lưu vào hieu_chinh.json
CALIB_FILE = "hieu_chinh.json"      # Số hiệu chỉnh riêng của robot (nằm trên Pi, không đưa lên git) – xem robot/calib.py

# =====================================================================
# [B] ARDUINO UNO – CHÂN, TRUYỀN THÔNG, AN TOÀN  (sửa xong phải nạp lại)
# =====================================================================
SERIAL_PORT = "auto"                # "auto" hoặc "/dev/ttyACM0", "/dev/ttyUSB0", "COM5"...
SERIAL_BAUD = 115200
CONTROL_PERIOD_MS = 20              # Chu kỳ vòng điều khiển tốc độ (20 ms = 50 Hz)
TELEMETRY_PERIOD_MS = 50            # Chu kỳ gửi dữ liệu về Pi (50 ms = 20 Hz)
CMD_TIMEOUT_MS = 500                # Mất lệnh từ Pi quá thời gian này -> Arduino tự dừng động cơ
HW_WATCHDOG = True                  # Bật watchdog phần cứng AVR (treo chương trình -> tự reset)

# Đảo chiều quay từng động cơ nếu đấu dây ngược (FL, FR, RL, RR)
# Bên phải lắp đối xứng bên trái nên chiều đảo ngược nhau. Kiểm tra bằng: python tools/motor_test.py enc --duty-all 0
# Robot thật 10/12/2026 (đỏ M1 -> OUT1/OUT3, trắng M2 -> OUT2/OUT4): FL, RL, RR quay LÙI với bộ cũ
# (False, True, False, True) -> đảo cả 3; FR (chưa quay được lúc thử) đảo theo đối xứng – cần kiểm tra lại.
# 12/12/2026 sau khi lắp lại: motor_test dir -> FL, RL, RR quay TIẾN; FR quay LÙI -> đảo FR.
MOTOR_INVERT = (True, True, True, False)

PWM_DEADZONE = 28                   # Bù vùng chết PWM (0..255) – động cơ bắt đầu quay từ giá trị này
PWM_TIMER1_FAST = True              # Đưa PWM chân D9/D10 lên ~980 Hz cho giống D5/D6
ACCEL_LIMIT_RPM_S = 300.0           # Giới hạn gia tốc của tốc độ đặt (RPM/s) – chống trượt bánh
SPEED_LPF_ALPHA = 0.5               # Hệ số lọc thông thấp tốc độ đo (0..1, 1 = không lọc)
IDLE_SPEED_RPM = 2.0                # Dưới ngưỡng này khi đặt 0 -> coi như đứng yên, ngắt PWM
DIR_SWITCH_RPM = 4.0                # Encoder 1 kênh: chỉ đổi dấu đếm khi bánh gần dừng

# --- Con quay MPU-6050 TRẦN (module HW-123 / GY-521) nối Arduino qua I2C: SDA -> A4, SCL -> A5, VCC -> 5V, GND -> GND ---
# CHỈ dành cho HEADING_SENSOR = "mpu6050_i2c" (mục [H0]). Module LE COMPASS V2 (chân GND, +5V, TX, RX) là UART,
# KHÔNG đấu kiểu này. Khi IMU_ENABLE = True firmware chủ động điều khiển A4/A5 làm I2C -> KHÔNG nối TX la bàn vào A4/A5.
# Đang dùng LE COMPASS V2 (mục [B2] ngay dưới) -> IMU_ENABLE = False.
# MPU-6050 KHÔNG có từ kế: đo góc quay TƯƠNG ĐỐI (0° = hướng robot lúc bật nguồn / mở main.py), không chỉ hướng Bắc.
# Không bị khung sắt nhà xưởng làm lệch như la bàn từ. Lúc Arduino khởi động phải để robot ĐỨNG YÊN ~1 s (đo độ lệch 0).
IMU_ENABLE = False                  # True CHỈ khi gắn MPU-6050 trần vào I2C A4/A5 (và LE_COMPASS_ENABLE = False)
IMU_I2C_ADDR = 0x68                 # Chân AD0 để trống / nối GND = 0x68; AD0 nối VCC = 0x69
IMU_YAW_SIGN = 1                    # Quay robot sang TRÁI mà góc GIẢM (module lắp úp ngược) -> đổi thành -1
                                    # Kiểm tra: python tools/motor_test.py imu
IMU_STILL_DPS = 1.0                 # Robot đứng yên & tốc độ quay đo < ngưỡng này -> tự hiệu chỉnh độ trôi con quay

# --- [B2] La bàn LE COMPASS V2 (STM32 + MPU6050, UART) nối ARDUINO – đã đo trên mạch thật 09/12/2026 ---
#   TX la bàn -> điện trở 4,7k -> A4          (la bàn phát mức 3,3 V, Arduino đọc được)
#   A5 -> 4,7k -> ● -> RX la bàn, ● -> 2×4,7k nối tiếp -> GND   (mức cao tại RX ≈ 3,2 V – KHÔNG nối thẳng A5)
#   +5V -> 5V, GND -> GND. Giao thức đo được: 115200 8N1, Arduino gửi 'z' -> la bàn trả 2 byte (cao, thấp),
#   số có dấu 16 bit CỘNG DỒN, GIẢM khi quay theo chiều kim đồng hồ. Đơn vị 0,1°/đơn vị theo tài liệu
#   "La Bàn V2" (Thế Giới Chip) – CHƯA kiểm chứng bằng phép xoay chính xác: kiểm tra bằng
#   python tools/motor_test.py imu (xoay trái đúng 90°) rồi chỉnh LE_COMPASS_DEG_PER_UNIT nếu cần.
#   Đổi bất kỳ mục nào dưới đây -> nạp lại Arduino (ROBOT MENU mục 8).
LE_COMPASS_ENABLE = True            # Firmware hỏi la bàn mỗi LE_COMPASS_PERIOD_MS, gửi góc về Pi trong dòng T
LE_COMPASS_BAUD = 115200            # Đo được 115000–115309 baud (2 lần đo)
LE_COMPASS_PERIOD_MS = 20           # Hỏi 'z' mỗi 20 ms (mỗi lần khóa ngắt ~0,27 ms)
LE_COMPASS_WAIT_US = 40             # Chờ byte đầu tối đa (đo được 6–16 µs; la bàn bận trả 100–500 µs -> bỏ lần đó)
LE_COMPASS_GAP_US = 40              # Chờ byte thứ 2 tối đa sau byte đầu
LE_COMPASS_DEG_PER_UNIT = 0.1       # Độ / 1 đơn vị giá trị la bàn
LE_COMPASS_YAW_SIGN = 1             # 1: giá trị la bàn tăng khi quay TRÁI (đã đo). Ngược -> -1

# A4 / A5 là 2 chân I2C của UNO -> khi IMU_ENABLE hoặc LE_COMPASS_ENABLE = True thì 2 tùy chọn dưới PHẢI để False
ESTOP_INPUT_ENABLE = False          # True: dùng nút dừng khẩn (tiếp điểm NC) nối A4 - GND. CHỈ BẬT KHI ĐÃ ĐẤU
                                    # (bật mà A4 để hở = robot luôn ở trạng thái DỪNG KHẨN)
BATTERY_SENSE_ENABLE = False        # True: đo áp pin 3S qua cầu phân áp vào A5. CHỈ BẬT KHI ĐÃ ĐẤU cầu
                                    # 10k/4.7k – chân A5 để hở đọc giá trị ngẫu nhiên -> báo "Pin yếu" giả
BATTERY_DIVIDER_R1_K = 10.0         # Điện trở trên (pin+ -> A5), kΩ
BATTERY_DIVIDER_R2_K = 4.7          # Điện trở dưới (A5 -> GND), kΩ
BATTERY_WARN_V = 10.8               # 3S: 3.6 V/cell -> cảnh báo pin yếu
BATTERY_CRIT_V = 10.2               # 3S: 3.4 V/cell -> dừng robot, yêu cầu sạc

# =====================================================================
# [C] BỘ ĐIỀU KHIỂN TỐC ĐỘ ĐỘNG CƠ: SAC + DOB (THÍCH NGHI)  (sửa xong nạp lại,
#     hoặc chỉnh trực tiếp khi đang chạy bằng: python tools/motor_test.py tune <ten> <gia_tri>)
# Tín hiệu đã chuẩn hóa: y = RPM / MOTOR_RPM_NOMINAL, u = duty -1..1
# =====================================================================
CONTROLLER_MODE = 2                 # 0 = PI (để so sánh), 1 = SAC, 2 = SAC + DOB (mặc định)

# --- SAC (Simple Adaptive Control – Kaufman/Barkana/Sobel) ---
SAC_TAU_M = 0.15                    # Hằng số thời gian mô hình mẫu (s): đáp ứng mong muốn
SAC_GAMMA_I = (5.0, 10.0, 10.0)       # Tốc độ thích nghi phần tích phân  [Ke, Kx, Ku]
SAC_GAMMA_P = (1.0, 0.3, 0.3)       # Hệ số thích nghi phần tỉ lệ       [Ke, Kx, Ku]
SAC_SIGMA = 0.1                     # Hệ số rò sigma-modification (chống trôi tham số)
SAC_K0 = (1.0, 0.4, 0.8)            # Độ lợi ban đầu                     [Ke, Kx, Ku]
SAC_K_MIN = (0.0, -1.5, -1.5)       # Chặn dưới độ lợi
SAC_K_MAX = (8.0, 3.0, 3.0)         # Chặn trên độ lợi
SAC_E_DEADBAND = 0.01               # Vùng chết sai số: |e| nhỏ hơn thì ngừng thích nghi (chống nhiễu)

# --- DOB (Disturbance Observer – bộ quan sát nhiễu) ---
DOB_KN = 0.90                       # Hệ số khuếch đại mô hình danh định  Pn(s) = Kn / (tau_n s + 1)
DOB_TAU_N = 0.10                    # Hằng số thời gian mô hình danh định (s) – nhận dạng bằng motor_test.py ident
DOB_TAU_Q = 0.12                    # Hằng số thời gian bộ lọc Q(s) = 1/(tau_q s + 1)
DOB_LIMIT = 0.6                     # Giới hạn biên độ nhiễu ước lượng được bù

# --- PI (chỉ dùng để so sánh trong báo cáo) ---
PI_KP = 1.0
PI_KI = 8.0

# =====================================================================
# [D] CAMERA & YOLO (Raspberry Pi)
# =====================================================================
CAMERA_BACKEND = "auto"             # "auto" (có cáp dẹt -> picamera2, chỉ webcam USB -> OpenCV) | "picamera2" | "opencv"
CAMERA_INDEX = 0                    # Số webcam khi dùng OpenCV: laptop 0 = camera liền máy, 1 = webcam USB rời
                                    # (xem danh sách: python examples/01_xem_camera.py --list; hoặc chạy với --camera 1)
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
CAMERA_FLIP = ""                    # "" | "h" | "v" | "hv" (lật ảnh nếu lắp camera ngược)
CAMERA_HFOV_DEG = 62.2              # Góc nhìn ngang Camera Module 2 (webcam USB: lấy theo thông số hãng, thường 60–78°)
CAMERA_VFOV_DEG = 48.8              # Góc nhìn dọc Camera Module 2
CAMERA_HEIGHT_M = 0.25              # Chiều cao tâm ống kính so với sàn (ĐO LẠI!)
CAMERA_TILT_DEG = 0.0               # Góc chúc xuống của camera (+ = chúc xuống)

MODEL_PATH = "models/best.onnx"     # best.onnx + best.metadata.json (xuất bằng training/export_model.py)
                                    # cũng nhận best.pt / *_ncnn_model (cần cài ultralytics)
YOLO_IMGSZ = 416                    # Theo kế hoạch train: ảnh 416 (ONNX tự lấy kích thước trong metadata)
YOLO_CONF = 0.25                    # Ngưỡng lọc của bộ nhận diện (thấp để trạm 1 lọt qua; trạm công nhận theo STATION_CONF)
YOLO_IOU = 0.50

# Tên & THỨ TỰ lớp phải TRÙNG với training/data.yaml và mô hình nhóm train bàn giao
# (kế hoạch train: 0 = tram_1, 1 = tram_2, 2 = tram_3). Khi xuất / nạp mô hình sẽ kiểm tra.
MODEL_CLASSES = ("tram_1", "tram_2", "tram_3")
# Lớp vật cản (nếu sau này train thêm). Mô hình 3 lớp hiện tại không có -> vật cản do NHẬN DIỆN SÀN phát hiện.
OBSTACLE_CLASSES = ("vat_can", "nguoi")

# =====================================================================
# [E] TRẠM & LỘ TRÌNH
# =====================================================================
# class       : tên lớp YOLO của biển báo trạm
# name        : chữ hiển thị trên màn hình
# wait_s      : thời gian dừng chờ công nhân bỏ rác / vải vụn
# marker_h_m  : chiều cao thật của biển báo / KHỐI SỐ (m) – dùng ước lượng khoảng cách (ĐO LẠI!)
# search_dir  : chiều quay khi tìm trạm: +1 = quay trái (CCW), -1 = quay phải (CW)
# heading_deg : (tùy chọn) góc gần đúng nhìn về trạm, None = không dùng. Với MPU-6050 góc tính TƯƠNG ĐỐI so với
#               hướng robot lúc bật (đặt robot ở vị trí xuất phát, luôn quay cùng 1 hướng); +90 = quay trái 90°
STATIONS = {
#   (kế hoạch ngày 1: chờ 15 s; yêu cầu đề tài ban đầu 20 s -> chỉ sửa wait_s)
#   marker_h_m = chiều cao CHỮ SỐ in trên trụ (mô hình khoanh chữ số), dùng tính khoảng cách tới trạm.
#   0,045 = ước lượng từ ảnh hộp carton ~8 cm (chữ số ~4–5 cm) – ĐO LẠI BẰNG THƯỚC! Đặt nhỏ hơn thật -> robot
#   dừng XA hơn (an toàn); đặt lớn hơn thật -> robot dừng GẦN hơn, có thể chạm trụ.
    1: {"class": "tram_1", "name": "TRẠM 1", "wait_s": 15.0, "marker_h_m": 0.045, "search_dir": -1, "heading_deg": None},
    2: {"class": "tram_2", "name": "TRẠM 2", "wait_s": 15.0, "marker_h_m": 0.045, "search_dir": -1, "heading_deg": None},
    3: {"class": "tram_3", "name": "TRẠM 3", "wait_s": 15.0, "marker_h_m": 0.045, "search_dir": -1, "heading_deg": None},
}
ROUTE = (1, 2, 3)                   # Thứ tự đi qua các trạm
ROUTE_LOOP = True                   # True: hết trạm 3 quay lại trạm 1 (chạy vòng liên tục)

# =====================================================================
# [F] DẪN HƯỚNG BẰNG THỊ GIÁC (visual servoing)
# =====================================================================
STATION_CONF = 0.35                 # Ngưỡng tin cậy để công nhận biển báo trạm. Mô hình v4 trên camera robot cho
                                    # trạm 2: 0,30–0,55, trạm 3 ở xa: 0,25–0,47 (thấp hơn webcam lúc train) -> 0,35;
                                    # nhầm lẻ tẻ 1 khung bị CONFIRM_FRAMES (3 khung liên tiếp) loại bỏ
STATION_CONF_BY_CLASS = {"tram_1": 0.30}   # Ngưỡng riêng: số "1" mảnh, mô hình v4 trên camera robot cho 0,30–0,56
CONFIRM_FRAMES = 3                  # Số khung hình liên tiếp thấy trạm mới chuyển sang tiếp cận
W_SEARCH = 0.55                     # Tốc độ quay khi tìm trạm (rad/s)
W_SEARCH_SLOW = 0.20                # Quay chậm khi vừa thoáng thấy trạm (chờ xác nhận)
SEARCH_TIMEOUT_S = 30.0             # Quá thời gian không tìm thấy -> báo lỗi
LOST_AUTO_RETRY_S = 10.0            # Tự tìm lại sau bao lâu khi báo không thấy trạm (0 = chờ người vận hành)

APPROACH_MODE = "rotate"            # "rotate": quay để căn giữa | "strafe": đi ngang (mecanum) để căn giữa
V_APPROACH_MAX = 0.22               # Tốc độ tiến tối đa (m/s)
V_APPROACH_MIN = 0.06               # Tốc độ tiến khi đã gần trạm (m/s)
K_W_CENTER = 1.0                    # Độ lợi quay căn giữa (rad/s trên đơn vị lệch -1..1)
W_MAX = 0.8                         # Giới hạn tốc độ quay (rad/s)
K_VY_CENTER = 0.15                  # Độ lợi đi ngang căn giữa (m/s) – chế độ strafe
EX_TURN_ONLY = 0.6                  # Lệch tâm lớn hơn ngưỡng này -> chỉ quay, không tiến
ARRIVE_DISTANCE_M = 0.45            # Khoảng cách coi là ĐÃ ĐẾN trạm (m)
SLOW_DISTANCE_M = 1.20              # Bắt đầu giảm tốc từ khoảng cách này (m)
ARRIVE_CENTER_TOL = 0.25            # Lệch tâm cho phép khi dừng tại trạm
ARRIVE_FRAMES = 3                   # Số khung hình liên tiếp thỏa điều kiện mới xác nhận đến trạm
TRACK_SMOOTH = 0.5                  # Lọc làm mượt vị trí biển báo (0..1)
TARGET_LOST_HOLD_S = 0.4            # Mất dấu ngắn: giữ lệnh cũ (giảm tốc) trong thời gian này
TARGET_LOST_TIMEOUT_S = 1.5         # Mất dấu lâu hơn -> quay lại chế độ tìm trạm

# ---- CHẾ ĐỘ LÀN THẲNG (bật bằng: python main.py --lane) ----
# Trụ trạm xếp THẲNG HÀNG dọc 1 đường, đặt LỆCH sang 1 bên đường đi của robot. Robot KHÔNG quay đầu:
# đi thẳng, đi ngang (mecanum) giữ cách trụ LANE_OFFSET_M, dừng CẠNH từng trụ chờ bỏ rác, rồi đi thẳng tiếp
# ngang qua trụ cũ tới trụ sau. Hết trạm cuối -> HOÀN THÀNH (không quay vòng).
# Khi trụ đã sát bên (ra khỏi khung camera) robot đi nốt quãng còn lại theo quãng đường đo bằng encoder.
LANE_MODE = False
LANE_SIDE = +1                      # +1: trụ ở bên PHẢI đường đi (nhìn theo hướng robot chạy), -1: bên TRÁI
LANE_OFFSET_M = 0.40                # Khoảng cách ngang từ tâm trụ tới đường giữa robot (m). Robot rộng ~0,34 m
                                    # -> 0,40 còn hở ~0,19 m giữa thân robot và trụ khi đi ngang qua
LANE_STOP_X_M = -0.12               # Dừng khi trụ cách CAMERA bao nhiêu mét theo chiều tiến (âm = trụ đã ở SAU camera).
                                    # -0,12 ≈ trụ ngang giữa thân robot (camera ở mép trước) – ĐO LẠI
LANE_SEARCH_V = 0.08                # Tốc độ bò thẳng tìm trụ kế tiếp (m/s)
LANE_SEARCH_MAX_M = 2.5             # Bò quá quãng này chưa thấy trụ -> đứng yên tìm (hết giờ -> KHÔNG TÌM THẤY)
LANE_VY_MAX = 0.08                  # Tốc độ đi ngang tối đa khi căn khoảng cách tới trụ (m/s)
LANE_K_Y = 0.6                      # Độ lợi căn ngang (m/s trên 1 m sai lệch)
LANE_SLOW_M = 0.60                  # Còn quãng này tới điểm dừng thì giảm dần tốc độ về V_APPROACH_MIN
LANE_W_MAX = 0.30                   # Giới hạn tốc độ quay khi giữ hướng thẳng (rad/s)
LANE_STRAFE = False                 # True: đi ngang để căn đúng LANE_OFFSET_M tới trụ. False (thật): CHỈ ĐI THẲNG –
                                    # đặt robot song song hàng trụ ngay từ đầu (đi ngang theo ước lượng camera làm robot lắc)
LANE_HOLD_ODOM = False              # Không có la bàn: True = giữ hướng theo góc tính từ encoder (encoder 1 kênh nhiễu ->
                                    # robot lắc trái/phải). False = không xoay, để bộ ĐK tốc độ 4 bánh tự giữ thẳng
LANE_OBST_ON_FRAMES = 3             # Làn thẳng: thấy vật cản trong làn bấy nhiêu khung liên tiếp mới dừng (chống báo giả)
LANE_ANY_CLASS = True               # Trụ mang số BẤT KỲ (tram_1/2/3) đều tính là "trụ kế tiếp": thứ tự trạm đã biết
                                    # (trụ gần nhất phía trước), nên mô hình đọc nhầm số 1↔2↔3 robot vẫn dừng đúng trụ
LANE_CONF = 0.20                    # Ngưỡng tin cậy nhận trụ ở chế độ làn (thấp hơn STATION_CONF: camera robot ban đêm
                                    # cho 0,2–0,4; khung lạc bị loại nhờ kiểm tra vị trí bên dưới)
LANE_CONFIRM_WINDOW = 5             # Thấy trụ CONFIRM_FRAMES lần trong 5 khung gần nhất (không cần liên tiếp)
LANE_PLAN_M = ()                    # Khoảng cách ĐO BẰNG THƯỚC (m): (camera lúc xuất phát -> tâm trụ 1, trụ 1 -> trụ 2,
                                    # trụ 2 -> trụ 3). Có số đo: robot dừng đúng trụ kể cả khi camera không nhận ra
                                    # (encoder), camera nhận ra thì tinh chỉnh. Đặt bằng: main.py --tram-cach 1.5,1.4,1.4
LANE_PLAN_TOL_M = 0.45              # Camera thấy "trụ" lệch vị trí đã đo quá mức này -> trụ khác / khung nhầm, bỏ
LANE_VISION_CORR_M = 0.15           # Camera được sửa điểm dừng so với số đo bằng thước tối đa bấy nhiêu (m)

DEPART_REVERSE_S = 0.0              # Lùi khỏi trạm trước khi tìm trạm kế (0 = không lùi, camera không thấy phía sau)
DEPART_REVERSE_V = 0.10             # Tốc độ lùi (m/s)

# --- Điều khiển tay (bàn phím trên giao diện) ---
MANUAL_V = 0.20                     # m/s tiến/lùi/đi ngang
MANUAL_W = 0.80                     # rad/s quay

# --- La bàn (giữ hướng) ---
HEADING_KP = 1.5                    # rad/s trên rad sai lệch hướng
HEADING_TOL_DEG = 8.0               # Sai số hướng chấp nhận khi quay về hướng gợi ý

# =====================================================================
# [G] PHÁT HIỆN VẬT CẢN BẰNG CAMERA
# =====================================================================
OBST_CONF = 0.50                    # Ngưỡng tin cậy vật cản
OBST_STOP_DISTANCE_M = 0.80         # Vật cản trong LÀN ĐƯỜNG robot (bề rộng thật) gần hơn khoảng này -> DỪNG
                                    # (khoảng cách ước lượng từ mép dưới khung = điểm chạm sàn)
OBST_ON_FRAMES = 2                  # Số khung liên tiếp thấy vật cản mới dừng (chống báo giả)
CAM_BLOCK_ENABLE = True             # Camera BỊ CHE / vật áp sát ống kính (ảnh gần như 1 màu hoặc tối đen) -> VẬT CẢN, dừng.
                                    # Vẫn hoạt động khi tắt nhận diện sàn (--no-floor)
CAM_BLOCK_STD = 12.0                # Độ tương phản ảnh (độ lệch chuẩn độ sáng 0..255) dưới mức này = ảnh 1 màu (bị che)
CAM_BLOCK_DARK = 15.0               # Độ sáng trung bình dưới mức này = tối đen (bị che)
CAM_BLOCK_FRAMES = 2                # Số khung liên tiếp bị che mới dừng
OBST_CLEAR_S = 1.5                  # Vật cản biến mất liên tục bao lâu mới chạy tiếp
OBST_CHECK_IN_SEARCH = True         # Kiểm tra vật cản cả khi đang quay tìm trạm
OBST_CHECK_IN_MANUAL = True         # Chế độ tay: chặn lệnh tiến khi có vật cản

# =====================================================================
# [G2] DẪN ĐƯỜNG BẰNG CAMERA – NHẬN DIỆN MẶT SÀN TRỐNG (không dán line)
# =====================================================================
FLOOR_ENABLE = True                 # Bật nhận diện sàn trống (phát hiện cả vật cản lạ YOLO chưa học)
FLOOR_TYPE = "auto"                 # "tile" = gạch / đá hoa bóng | "concrete" = bê tông / epoxy | "auto"
FLOOR_PROC_WIDTH = 160              # Độ phân giải xử lý (nhỏ = nhanh); 160x120 là đủ
FLOOR_BINS = 32                     # Số "tia" quét (cột ảnh)
FLOOR_MAX_RANGE_M = 3.0             # Tầm quét tối đa (m)
FLOOR_REF_ROWS = (0.84, 0.98)       # Vùng tham chiếu (sàn ngay trước robot) theo chiều cao ảnh
FLOOR_REF_COLS = (0.33, 0.67)       # ... theo chiều ngang ảnh
FLOOR_INIT_ROWS = (0.62, 0.98)      # Vùng học LẦN ĐẦU / khi nhấn F (lớn, phủ vài viên gạch) – phải trống
FLOOR_INIT_COLS = (0.12, 0.88)
FLOOR_BOTTOM_CROP = 0.0             # Tỉ lệ đáy ảnh bị thân robot che (bỏ qua)
FLOOR_LIKE_RATIO = 0.12             # Ngưỡng "giống sàn" (nhỏ = dễ coi là sàn, lớn = nhạy vật cản)
FLOOR_LEARN_RATE = 0.08             # Tốc độ thích nghi màu sàn khi đang chạy (đổi loại sàn)
FLOOR_MIN_OBST_HEIGHT_M = 0.08      # Chỉ vật NHÔ CAO hơn mức này mới là vật cản (bỏ vết bẩn, vạch sơn)
FLOOR_STOP_ENABLE = True            # Sàn bị chặn trong làn đường < OBST_STOP_DISTANCE_M -> dừng

# --- Bộ lái cục bộ (lách vật cản theo khe trống) ---
NAV_AVOID_ENABLE = True             # True: lách vật cản còn ở xa; vật cản trong làn gần hơn OBST_STOP_DISTANCE_M
                                    #       thì LUÔN DỪNG. False: không lách, chỉ dừng chờ.
ROBOT_HALF_WIDTH_M = 0.17           # 1/2 bề rộng robot kể cả bánh (ĐO LẠI!)
NAV_SAFETY_MARGIN_M = 0.05          # Khoảng an toàn thêm mỗi bên
NAV_LOOKAHEAD_M = 1.5               # Nhìn trước bao xa để chọn khe đi
NAV_SLOW_DISTANCE_M = 1.2           # Bắt đầu giảm tốc khi vật cản gần hơn khoảng này
NAV_AVOID_MODE = "strafe"           # "strafe": đi chéo/ngang tránh (mecanum, giữ camera nhìn đích) | "turn"
NAV_W_DIR = 0.6                     # Trọng số giữ hướng đích khi chọn khe
NAV_K_TURN = 1.2                    # Độ lợi quay về khe (chế độ turn)

# =====================================================================
# [G3] DẠY – LẶP LỘ TRÌNH BẰNG CAMERA (teach & repeat, khi trạm kế tiếp bị khuất)
# =====================================================================
ROUTE_ENABLE = True
ROUTE_DIR = "routes"                # Thư mục lưu lộ trình đã dạy (leg_<từ>_to_<đến>.npz)
ROUTE_KF_SPACING_M = 0.25           # Khoảng cách giữa 2 ảnh mốc khi dạy
ROUTE_KF_TURN_DEG = 12.0            # Hoặc quay quá góc này thì thêm ảnh mốc
ROUTE_FEATURES = 400                # Số đặc trưng ORB mỗi ảnh
ROUTE_FLOOR_EXCLUDE = 0.40          # Bỏ phần sàn dưới đáy ảnh khi lấy đặc trưng (ron gạch lặp lại)
ROUTE_MIN_MATCHES = 18              # Ít hơn số điểm khớp này -> coi như mất dấu
ROUTE_LOST_S = 2.5                  # Mất dấu lâu hơn -> chuyển sang quay tìm trạm
ROUTE_V = 0.18                      # Tốc độ tiến khi chạy theo lộ trình (m/s)
ROUTE_K_W = 1.2                     # Độ lợi quay theo độ lệch ảnh mốc
ROUTE_HANDOFF_DISTANCE_M = 2.5      # Thấy biển trạm gần hơn khoảng này -> chuyển sang tiếp cận bằng YOLO

# =====================================================================
# [H0] CẢM BIẾN HƯỚNG ĐANG LẮP TRÊN ROBOT (chỉ phía Pi – KHÔNG ảnh hưởng firmware / mã băm cấu hình)
#   "le_compass_v2" : module LE COMPASS V2 (bên trong MPU6050 + STM32), 4 chân GND, +5V, TX, RX = UART.
#                     TX/RX KHÔNG phải SDA/SCL. Firmware đọc qua A4/A5: hỏi 'z' (115200 8N1), la bàn trả 2 byte
#                     (số có dấu, 0,1°/đơn vị) – đo trên mạch thật 09/12/2026, xoay robot kiểm tra ĐÚNG CHIỀU.
#                     Mất la bàn: robot vẫn chạy nhưng KHÔNG giữ hướng (chỉ cảnh báo, không tạo góc giả).
#                     Đo lại tín hiệu: ROBOT MENU 10 -> 1 (python tools/le_compass_probe.py).
#   "mpu6050_i2c"   : MPU-6050 trần nối Arduino I2C (SDA -> A4, SCL -> A5), cần IMU_ENABLE = True ở mục [B].
#   "none"          : không có cảm biến hướng.
# =====================================================================
HEADING_SENSOR = "le_compass_v2"

# =====================================================================
# [H] LA BÀN TỪ (GY-271) NỐI I2C CỦA RASPBERRY PI – TÙY CHỌN, MẶC ĐỊNH TẮT
#     KHÔNG liên quan tới LE COMPASS V2. Chỉ bật mục này nếu gắn la bàn từ
#     QMC5883L/HMC5883L vào I2C của Pi (SDA=GPIO2, SCL=GPIO3).
# =====================================================================
COMPASS_ENABLE = False
COMPASS_TYPE = "auto"               # "auto" = tự nhận theo địa chỉ I2C | "qmc5883l" (0x0D) | "qmc5883p" (0x2C) | "hmc5883l" (0x1E)
                                    # Thử: python tools/compass_calibrate.py --test   (không thấy la bàn -> robot vẫn chạy, chỉ báo cảnh báo)
COMPASS_I2C_BUS = 1
COMPASS_CAL_FILE = "compass_cal.json"   # Tạo bằng: python tools/compass_calibrate.py

# =====================================================================
# [I] HIỂN THỊ & GIAO DIỆN VẬN HÀNH
# =====================================================================
DISPLAY_GUI = True                  # Màn hình HDMI/DSI gắn Pi (cửa sổ OpenCV)
DISPLAY_FULLSCREEN = False
DISPLAY_SIZE = (800, 480)           # Hợp màn hình 5"/7" phổ biến
FONT_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"   # Font có dấu tiếng Việt
LCD1602_ENABLE = False              # Thêm LCD 16x2 I2C (PCF8574) trên I2C của Pi
LCD1602_ADDR = 0x27

# =====================================================================
# [J] NÚT NHẤN / CÒI TRÊN RASPBERRY PI (tùy chọn)
# =====================================================================
GPIO_ENABLE = False
BTN_START_PIN = 17                  # Nút START/PAUSE (NO, nối GND)
BTN_STOP_PIN = 27                   # Nút STOP (NO, nối GND)
BUZZER_PIN = 18                     # Còi chíp 5V qua transistor

# =====================================================================
# [K] AN TOÀN PHẦN MỀM PHÍA PI
# =====================================================================
LINK_TIMEOUT_S = 1.0                # Không nhận dữ liệu Arduino -> lỗi mất kết nối
CAMERA_TIMEOUT_S = 2.0              # Không có khung hình mới -> lỗi camera
LOOP_MIN_PERIOD_S = 0.05            # Vòng lặp chính tối đa 20 Hz
LOG_DIR = "logs"
