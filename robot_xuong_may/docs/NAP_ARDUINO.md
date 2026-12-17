# ĐẤU DÂY & NẠP ARDUINO (làm lúc 10:00)

> In bảng đấu dây để tích từng dây: **`docs/BANG_DAU_DAY_ARDUINO.xlsx`**
> (sheet *Dau day Arduino* · *Nguon - an toan* · *Truoc khi nap*). Chi tiết điện: `docs/WIRING.md`.

**Lưu ý:** firmware Arduino **không phụ thuộc** mô hình YOLO nên nạp lúc nào cũng được, kể cả khi nhóm chưa train xong.
Mô hình (`models/best.onnx`) chỉ chép vào Raspberry Pi, không nạp xuống Arduino.

## 1. Sơ đồ chân Arduino UNO

![Sơ đồ chân Arduino](img/so_do_chan_arduino.png)

| Chân UNO | Nối tới | Chức năng |
|---|---|---|
| D0 / D1 | cổng USB → Raspberry Pi | Serial 115200 + nguồn Arduino |
| **D2** | Encoder **FL** – C1 | xung bánh trước-trái (INT0) |
| **D3** | Encoder **FR** – C1 | xung bánh trước-phải (INT1) |
| **D4** | L298N #1 – IN1 | chiều bánh FL |
| **D5** ~ | L298N #1 – **ENA** (tháo jumper) | PWM bánh FL |
| **D6** ~ | L298N #1 – **ENB** (tháo jumper) | PWM bánh FR |
| **D7** | L298N #1 – IN2 | chiều bánh FL |
| **D8** | L298N #1 – IN3 | chiều bánh FR |
| **D9** ~ | L298N #2 – **ENA** (tháo jumper) | PWM bánh RL |
| **D10** ~ | L298N #2 – **ENB** (tháo jumper) | PWM bánh RR |
| **D11** | L298N #1 – IN4 | chiều bánh FR |
| **D12** | L298N #2 – IN1 | chiều bánh RL |
| **D13** | L298N #2 – IN2 | chiều bánh RL (LED "L" sáng theo – bình thường) |
| **A0** | L298N #2 – IN3 | chiều bánh RR |
| **A1** | L298N #2 – IN4 | chiều bánh RR |
| **A2** | Encoder **RL** – C1 | xung bánh sau-trái (PCINT10) |
| **A3** | Encoder **RR** – C1 | xung bánh sau-phải (PCINT11) |
| **A4** | LE COMPASS V2 **TX → 4,7 kΩ → A4** | firmware nhận 2 byte góc (`LE_COMPASS_ENABLE = True`, `WIRING.md` mục 2a) |
| **A5** | **A5 → 4,7 kΩ → RX** la bàn; RX → 2 × 4,7 kΩ → GND | firmware phát lệnh `'z'`; cầu chia áp: RX ≈ 3,2 V |
| 5V | VCC 4 encoder + +5V la bàn | nguồn 5 V |
| GND | GND 4 encoder + GND L298N #1 + GND L298N #2 | **mass chung – bắt buộc** |

Động cơ: FL → L298N #1 OUT1/OUT2 · FR → L298N #1 OUT3/OUT4 · RL → L298N #2 OUT1/OUT2 · RR → L298N #2 OUT3/OUT4.
Encoder JGB37-520 (board ghi `M1 GND C1 C2 VCC M2`): chỉ dùng **C1**, để trống **C2** (UNO không đủ chân cho cả 2 kênh).

> **La bàn LE COMPASS V2** (chân `GND +5V TX RX`) là module **UART, KHÔNG phải I2C**: không nối TX/RX vào A4/A5 như SDA/SCL.
> Firmware robot **đọc la bàn qua A4/A5** (hỏi `'z'`, nhận 2 byte, 115200 – đo trên mạch thật 09/12/2026, `WIRING.md` mục 2a);
> đo lại tín hiệu khi cần: ROBOT MENU 10 → 1. Chỉ module **MPU-6050 trần** (ghi `VCC GND SCL SDA XDA XCL AD0 INT`) mới nối
> SDA → A4, SCL → A5 (`WIRING.md` mục 2b, `HEADING_SENSOR = "mpu6050_i2c"`).
> A4/A5 dành cho cảm biến hướng nên **không còn** chân báo nút dừng khẩn / đo áp pin về Arduino
> (`ESTOP_INPUT_ENABLE`, `BATTERY_SENSE_ENABLE` phải để `False`) – nút nấm đỏ vẫn cắt nguồn động cơ bằng phần cứng.
> Cấu hình hiện tại: `LE_COMPASS_ENABLE = True`, `IMU_ENABLE = False` (hai cảm biến không bật cùng lúc – trùng A4/A5).
> Mất la bàn: Arduino vẫn chạy, cờ góc = 0, Pi cảnh báo "không giữ hướng".

## 2. Sơ đồ nguồn

![Sơ đồ nguồn](img/so_do_nguon.png)

## 3. Các bước nạp

| Khi | Việc | Lệnh | Đúng khi |
|---|---|---|---|
| **trước 10:00** (cần Internet) | cài arduino-cli + core, biên dịch thử | `python flash_arduino.py --install-cli --compile-only` | không lỗi; khoảng 20 KB (~61 %), RAM khoảng 1 KB (~50 %) |
| trước 10:00 | soát `robot/config.py` nhóm [B], [H0] | — | `LE_COMPASS_ENABLE = True`, `IMU_ENABLE = False`; `ESTOP_INPUT_ENABLE`, `BATTERY_SENSE_ENABLE` = False; `HEADING_SENSOR = "le_compass_v2"`; dây la bàn: TX → 4,7 kΩ → A4, A5 → cầu chia áp → RX |
| 10:00 | tắt nguồn động cơ, kê robot lên | — | — |
| 10:00 | cắm USB Arduino, tìm cổng | `ls /dev/ttyACM* /dev/ttyUSB*` (Windows: Device Manager → Ports) | `/dev/ttyACM0` hoặc `/dev/ttyUSB0` / `COMx` |
| 10:05 | **nạp** | `python flash_arduino.py` (thêm `--port …` nếu cần) | `Arduino trả lời: I,ROBOT_FW,1.1.0,<mã>,20,2,0` (số cuối 0 = bình thường với LE COMPASS V2; 104 = thấy MPU-6050 trần) → **KHỚP cấu hình – nạp thành công!** |
| 10:10 | bật nguồn động cơ, thử lệnh | `python examples/03_gui_lenh_arduino.py --port /dev/ttyACM0` | 4 bánh quay ~30 RPM 2 s rồi tự dừng |
| 10:15 | chiều quay + encoder | `python tools/motor_test.py dir` | từng bánh quay tiến; sai → sửa `MOTOR_INVERT` → nạp lại |
| 10:20 | la bàn LE COMPASS V2 | `python tools/motor_test.py params` rồi `python tools/motor_test.py imu` (bánh không quay) | `Đọc la bàn : CÓ`; xoay trái đúng 90° → `ĐÚNG CHIỀU … +90°` (lệch > 5° → sửa `LE_COMPASS_DEG_PER_UNIT` theo gợi ý, nạp lại). Đo lại tín hiệu: ROBOT MENU 10 → 1 |
| 10:25 | tỉ số truyền | `python tools/motor_test.py count --turns 10` | sai lệch < 3 % |
| 10:30 | nhận dạng động cơ | `python tools/motor_test.py ident` | ghi `PWM_DEADZONE`, `DOB_KN`, `DOB_TAU_N` → nạp lại |

Lỗi `avrdude: stk500_recv(): programmer is not responding`: sai cổng, cổng đang bị `main.py` mở, cáp USB chỉ sạc,
hoặc bản clone cần driver CH340 (Windows). `Permission denied` trên Pi: `sudo usermod -aG dialout $USER` rồi đăng nhập lại.

Không thấy `/dev/ttyACM0`, Pi báo thiếu điện liên tục (`throttled=0x5000x`) hoặc `journalctl -k` có `usb … error -71 … Maybe the USB cable is bad?`: **cáp USB hỏng / đầu cắm lỏng** → thay cáp tốt, cố định cáp bằng băng dính, `sudo reboot` (bộ chia USB của Pi có thể treo sau các lỗi -71). Đang quay tay bánh mà "Mất kết nối Arduino" → cáp bị lay.

Encoder hỏng / nhiễu mà vẫn phải cho robot chạy: đặt `DRIVE_OPEN_LOOP = True` trong `robot/config.py` (chỉ phía Pi, **không cần nạp lại Arduino**) → Pi gửi lệnh vòng hở `O,duty` (duty = RPM / `OPEN_LOOP_FULL_RPM`) thay cho `W,rpm`. Hướng vẫn giữ bằng la bàn; tốc độ phụ thuộc tải/pin, odometry sai. Sửa xong encoder thì đặt lại `False`.

## 4. Firmware đã được kiểm chứng đến đâu

| Đã kiểm | Kết quả |
|---|---|
| Biên dịch với **Arduino AVR core 1.8.6** (giống `arduino-cli`), board UNO, bật `-Wall -Wextra` | 0 cảnh báo · 16 202 byte chương trình (49 %) · 797 byte RAM (39 %) |
| Chạy file `.elf` trên **chip ATmega328P mô phỏng** (simavr) + mô hình 4 động cơ đọc PWM / chân chiều, sinh xung encoder (`tests/test_firmware_sim.py`) | khởi động gửi `I,ROBOT_FW…` sau 4 ms · bám 50 RPM ±1 sau ~0.6 s · mất lệnh 0.5 s → tự dừng · đảo chiều kiểu mecanum · `E,1` phanh và bỏ qua mọi lệnh `W` · lệnh sai → `A,ERR` |
| **Chưa kiểm** | board thật, động cơ thật, encoder thật – làm ở các bước 10:10–10:30 bảng trên |
