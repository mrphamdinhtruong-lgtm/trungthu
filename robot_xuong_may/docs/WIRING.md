# SƠ ĐỒ ĐẤU DÂY – ROBOT THU GOM RÁC XƯỞNG MAY

> Mọi chân dưới đây khớp với `firmware/robot_firmware/robot_firmware.ino` và `robot/config.py`.
> Nếu đổi chân phải sửa cả hai file rồi chạy lại `python flash_arduino.py`.
> Sơ đồ hình: `img/so_do_chan_arduino.png`, `img/so_do_nguon.png` (`img/so_do_mpu6050.png` chỉ cho MPU-6050 trần, mục 2b) ·
> Bảng tích từng dây: `BANG_DAU_DAY_ARDUINO.xlsx` ·
> **La bàn đang lắp: LE COMPASS V2 = module UART (GND, +5V, TX, RX), KHÔNG phải I2C – firmware robot đọc qua A4/A5 (mục 2a).**
> Các bước nạp: `NAP_ARDUINO.md`.

![Sơ đồ chân Arduino](img/so_do_chan_arduino.png)

## 1. Sơ đồ nguồn

```
 PIN LiPo 3S (11.1 V, đầy 12.6 V)
   │
   ├── CẦU CHÌ 10 A ── CÔNG TẮC NGUỒN CHÍNH
   │                        │
   │                        ├── NÚT DỪNG KHẨN (nấm đỏ, tiếp điểm NC) ──┬── L298N #1  [+12V]  (động cơ FL, FR)
   │                        │      (cắt NGUỒN ĐỘNG CƠ bằng phần cứng)  └── L298N #2  [+12V]  (động cơ RL, RR)
   │                        │
   │                        └── MẠCH HẠ ÁP 5 V ≥ 3 A (XL4015 5A / UBEC 5V-5A) ─┬── Raspberry Pi 4 (USB-C hoặc chân 5V+GND)
   │                                                                             │      │
   │                                                                             │      └── USB ── Arduino UNO (nguồn + dữ liệu)
   │                                                                             │                  └── 5V ── la bàn LE COMPASS V2
   │                                                                             └── 5V ── VCC 4 encoder (dây XANH DƯƠNG)

 GND: nối CHUNG pin – L298N #1 – L298N #2 – Arduino – Raspberry Pi (rất quan trọng)
```

| Hạng mục | Khuyến nghị |
|---|---|
| Nguồn Pi 4 | Mạch hạ áp riêng 5.1 V ≥ 3 A (Pi 4 + camera + Arduino ~ 1.5–2.5 A). **Không** lấy 5 V từ L298N. Biểu tượng "tia sét" trên màn hình = thiếu áp. |
| Dây động cơ | ≥ 0.5 mm² (AWG 20). Dòng khởi động JGB37-520 ~1–1.5 A/động cơ. |
| Tụ lọc | 470–1000 µF / 25 V tại đầu vào mỗi L298N; 100 nF song song mỗi động cơ (chống nhiễu encoder). |
| Dừng khẩn | Nấm đỏ NC **cắt nguồn động cơ** bằng phần cứng. A4 dành cho cảm biến hướng nên không báo nút về Arduino (`ESTOP_INPUT_ENABLE = False`). |
| Pin LiPo | **Bắt buộc** gắn còi báo áp thấp từng cell (Arduino không đo áp pin, `BATTERY_SENSE_ENABLE = False`); không xả dưới 3.3 V/cell. |

## 2. Arduino UNO R3

| Chân UNO | Nối tới | Chức năng | Ghi chú |
|---|---|---|---|
| USB (D0/D1) | Raspberry Pi USB | Serial 115200 8N1 | Không dùng D0/D1 cho việc khác |
| **D2** | Encoder FL – dây **VÀNG** (chân C2 trên mạch encoder) | Ngắt INT0 | 1 kênh là đủ (mục 4) |
| **D3** | Encoder FR – dây **VÀNG** (C2) | Ngắt INT1 | |
| **A2** | Encoder RL – dây **VÀNG** (C2) | Ngắt PCINT10 | dùng như chân số |
| **A3** | Encoder RR – dây **VÀNG** (C2) | Ngắt PCINT11 | dùng như chân số |
| **D5** (PWM) | L298N #1 **ENA** | PWM bánh FL | **tháo jumper ENA** |
| **D4** | L298N #1 IN1 | Chiều FL | |
| **D7** | L298N #1 IN2 | Chiều FL | |
| **D6** (PWM) | L298N #1 **ENB** | PWM bánh FR | **tháo jumper ENB** |
| **D8** | L298N #1 IN3 | Chiều FR | |
| **D11** | L298N #1 IN4 | Chiều FR | |
| **D9** (PWM) | L298N #2 **ENA** | PWM bánh RL | **tháo jumper ENA** |
| **D12** | L298N #2 IN1 | Chiều RL | |
| **D13** | L298N #2 IN2 | Chiều RL | LED onboard sáng theo – bình thường |
| **D10** (PWM) | L298N #2 **ENB** | PWM bánh RR | **tháo jumper ENB** |
| **A0** | L298N #2 IN3 | Chiều RR | |
| **A1** | L298N #2 IN4 | Chiều RR | |
| **A4** | LE COMPASS V2 **TX → 4,7 kΩ → A4** | Firmware nhận 2 byte góc (UART phần mềm 115200, `LE_COMPASS_ENABLE = True`) | GIỮ NỐI khi chạy firmware robot (mục 2a) |
| **A5** | **A5 → 4,7 kΩ → RX** la bàn, RX → 2 × 4,7 kΩ → GND | Firmware phát lệnh `'z'` (mức cao tại RX ≈ 3,2 V) | cầu chia áp bắt buộc (mục 2a) |
| 5V | **+5V la bàn** | Nguồn 5 V | VCC 4 encoder lấy từ mạch hạ áp 5 V (mục 1, mục 4) |
| GND | GND 2 L298N (dây GND encoder về đây), GND la bàn | Mass chung | |

> Arduino UNO chỉ có 18 chân I/O khả dụng (trừ D0/D1). 4 động cơ × 3 chân + 4 encoder + 2 chân A4/A5 (cảm biến hướng) = **18 chân – dùng hết**.
> Vì vậy mỗi encoder chỉ nối **1 kênh** (trên robot này là dây vàng = C2; dây xanh lá = C1 để trống – kênh nào cũng cho cùng số xung); chiều quay được suy ra từ lệnh (firmware chỉ đổi chiều đếm khi bánh gần dừng nên không bị đếm sai lúc đảo chiều).

**Khuyến nghị:** điện trở 10 kΩ kéo xuống GND tại mỗi chân ENA/ENB để động cơ chắc chắn tắt trong lúc Arduino khởi động / nạp chương trình.

### 2a. La bàn LE COMPASS V2 (cảm biến hướng ĐANG LẮP) – module UART, firmware robot đọc qua A4/A5

**Cập nhật 09/12/2026 – firmware robot ĐỌC la bàn** (`robot/config.py` nhóm [B2]: `LE_COMPASS_ENABLE = True`,
`IMU_ENABLE = False`). Mỗi 20 ms Arduino phát `'z'` (0x7A) ra **A5**, nhận **2 byte** (cao, thấp) trên **A4**
ở **115200 8N1** (UART phần mềm, tắt ngắt ≤ 0,27 ms/lần – mô phỏng: không mất xung encoder), cộng dồn độ đổi
→ góc 0…360° gửi lên Pi trong telemetry `T,…` (cờ bit3 = góc hợp lệ; > 300 ms không có trả lời → cờ = 0, Pi cảnh báo).
Chỉ hỏi khi đường Pi → Arduino đang rảnh (không mất lệnh); giá trị nhảy bất thường bị bỏ, nhảy 2 lần liền → đồng bộ lại.

**Đấu dây khi chạy firmware robot** (= dây đã kiểm tra ngày 09/12/2026) – rút USB Arduino trước khi đấu:

| Chân LE COMPASS V2 | Nối tới Arduino UNO | Kiểm tra (đo thật) |
|---|---|---|
| GND | **GND** | mass chung – bắt buộc |
| +5V | **5V** | 4,85 V khi có tải |
| TX | **4,7 kΩ → A4** (hàn nối tiếp trên dây, gần la bàn) | TX ↔ đầu A4: 4,54 kΩ; TX nghỉ 3,37 V |
| RX | **A5 → 4,7 kΩ → ● → RX**; ● → **2 × 4,7 kΩ** nối tiếp → **GND** | A5↔● 4,39 kΩ; ●↔GND 9,26 kΩ; A5↔GND 13,8 kΩ; RX khi A5 mức cao **3,17 V** |

* Kiểm tra sau khi nạp: `python tools/motor_test.py params` → `Đọc la bàn : CÓ – góc hiện tại …`;
  `python tools/motor_test.py imu` → đặt góc 0, xoay chậm robot **trái đúng 90°** → kiểm tra dấu + gợi ý `LE_COMPASS_DEG_PER_UNIT`.
* Thang đo `LE_COMPASS_DEG_PER_UNIT = 0.1` theo tài liệu Thế Giới Chip; xoay tay đo được 312°/360° và 145°/180° (chưa
  chắc do xoay tay / gắn nghiêng / la bàn) → **xác nhận bằng lệnh `imu`**, sửa hệ số nếu lệch > 5° rồi nạp lại.
* Giá trị la bàn là góc **cộng dồn** (không quay về 0 sau 360°), quay **theo** chiều kim đồng hồ → giảm
  (= quy ước dương = quay trái của robot, `LE_COMPASS_YAW_SIGN = 1`). Lệnh `G` chỉ đặt mốc 0 trên Arduino (không gửi `'a'`).

Phần dưới: lịch sử đo + bản chẩn đoán (chỉ dùng khi cần đo lại tín hiệu).

Module **LE COMPASS V2** (bên trong MPU6050 + STM32) có 4 chân **GND, +5V, TX, RX** – đây là cổng **UART**, **KHÔNG phải I2C**:
**không** nối TX/RX vào A4/A5 như SDA/SCL. Chưa có tài liệu nhà sản xuất (baud, khung dữ liệu, cách mã hóa góc), nên firmware
robot **chưa đọc được** la bàn này: robot vẫn chạy nhưng **không giữ hướng** (có cảnh báo, không tạo góc giả).
`robot/config.py`: `HEADING_SENSOR = "le_compass_v2"`.

**Đấu dây ĐỂ ĐO TÍN HIỆU** (bản chẩn đoán `firmware/le_compass_sniffer`, ROBOT MENU 10 → 1) – rút USB Arduino trước khi đấu:

| Chân LE COMPASS V2 | Nối tới Arduino UNO | Ghi chú |
|---|---|---|
| GND | **GND** | mass chung – bắt buộc |
| +5V | **5V** | cùng nguồn 5 V của Arduino → mức TX không vượt 5 V của chân A4 |
| TX | **điện trở 1 kΩ → A4** | chỉ nối **sau khi** đã nạp bản chẩn đoán (firmware robot hiện tại, `IMU_ENABLE = True`, dùng A4 làm I2C); 1 kΩ hạn dòng ≤ 5 mA nếu lỡ cắm khi A4 đang là I2C |
| RX | **KHÔNG NỐI** khi chỉ đo; **bản chẩn đoán 1.1** (lệnh hỏi `'z'`): **A5 → 4,7 kΩ → RX**, và từ RX → **2 × 4,7 kΩ nối tiếp** → GND | cầu chia áp: mức cao tại RX ≈ 4,85 × 9,4 / 14,1 ≈ **3,2 V** (chân RX chưa rõ chịu 5 V; STM32 không chịu 5 V tối đa VDD + 0,3 ≈ 3,67 V) |

* **KHÔNG** nối dây la bàn nào vào Raspberry Pi (GPIO Pi chỉ chịu 3,3 V; nguồn 5 V của la bàn không chứng minh TX là 3,3 V),
  **không** dùng D0/D1 (đang là USB tới Pi), **không** nối vào A5.
* Đo: ROBOT MENU 10 → 1 → gõ `c` (nạp bản chẩn đoán → đấu dây → Enter). Báo cáo baud / kiểu khung / bảng hex lưu ở
  `logs/le_compass_<ngày_giờ>.txt`. Bản chẩn đoán đo được 1200 … 115200 baud (mô phỏng ATmega328P); nhanh hơn → báo "QUÁ NHANH".
* Xong việc: ROBOT MENU **8** nạp lại firmware robot – **giữ nguyên dây la bàn** khi `LE_COMPASS_ENABLE = True`
  (chỉ khi `LE_COMPASS_ENABLE = False` / `IMU_ENABLE = True` mới phải rút TX khỏi A4 và dây A5 trước).
* **Kết quả đo 09/12/2026** (mạch thật): nguồn la bàn 4,85 V; TX nghỉ **3,37 V** (logic 3,3 V); 3 lần ghi (3 s, 3 s, 8 s
  kèm nhấn nút) → **0 xung**: la bàn **không tự phát**. Trang LE Electronics (La bàn số v2, ROBO-0007) chỉ ghi
  *"UART – Baudrate 115200"*; link code mẫu (trang v1) đã bị xóa. Tài liệu "La Bàn V2" của **Thế Giới Chip** ghi:
  gửi `'z'` → la bàn trả **2 byte** (cao, thấp) = số 16 bit, đơn vị 0,1°; `'a'` = đặt lại góc 0 → **chưa phải tài liệu LE**,
  kiểm chứng bằng: `python tools/le_compass_probe.py --send 7a` (bản chẩn đoán 1.1, phát `'z'` 20 lần, ghi trả lời).
* **Kết quả `--send 7a` (mạch thật, bản chẩn đoán 1.1):** 20/20 lần trả **đúng 2 byte**, 115309 baud, 8N1/8N2 khớp 100 %,
  trễ trả lời trung vị 10 µs (tối đa 0,5 ms); nằm yên dao động ≤ 0,1; xoay → giá trị đổi (ví dụ 1228 → −220 khi xoay
  nửa vòng theo chiều kim đồng hồ). Vì la bàn **chỉ trả lời khi được hỏi**, Arduino tự chọn lúc hỏi → đọc được bằng
  phần mềm trên A4/A5 (không cần SC16IS750 / Mega). SoftwareSerial vẫn **không dùng** (trùng ngắt encoder A2/A3).

### 2b. (Phương án khác) Con quay MPU-6050 TRẦN nối I2C – KHÔNG áp dụng cho LE COMPASS V2

Chỉ dùng mục này nếu thay bằng module MPU-6050 trần (HW-123 / GY-521, có chân SDA/SCL) và đặt `HEADING_SENSOR = "mpu6050_i2c"`.

![Sơ đồ đấu MPU-6050](img/so_do_mpu6050.png)

| Chân module MPU-6050 (HW-123 / GY-521) | Nối tới Arduino UNO | Ghi chú |
|---|---|---|
| VCC | **5V** | module có ổn áp 3.3 V sẵn |
| GND | **GND** | mass chung |
| SCL | **A5** | I2C xung nhịp |
| SDA | **A4** | I2C dữ liệu |
| XDA, XCL | để trống | I2C phụ – không dùng |
| AD0 | để trống | địa chỉ 0x68 (nối VCC → 0x69, khi đó sửa `IMU_I2C_ADDR`) |
| INT | để trống | không dùng |

* MPU-6050 = con quay 3 trục + gia tốc kế, **không có từ kế** → đo **góc quay tương đối** (0° = hướng lúc bật / mở main.py),
  không bị khung sắt nhà xưởng làm lệch. Firmware tích phân tốc độ quay trục Z ở 50 Hz, tự bù độ trôi khi robot đứng yên.
* Gắn module **ở giữa robot** (gần tâm quay, giữa 4 bánh), **nằm ngang** (chữ in hướng lên), cố định chắc; cách L298N /
  động cơ ≥ 8–10 cm; dây I2C ≤ 30 cm, đi riêng không bó chung dây động cơ. Lệch tâm vài cm không sao (con quay đo tốc độ quay).

![Gợi ý bố trí MPU-6050 trên robot](img/so_do_bo_tri_mpu.png)

* Bật nguồn / mở `main.py`: để robot **đứng yên ~1 s** (Arduino đo độ lệch 0 của con quay).
* Nếu bo có đầu cắm trắng 4 chân thì vẫn nên hàn/cắm vào **hàng chân có in chữ** để chắc chắn đúng thứ tự VCC-GND-SCL-SDA.
* Kiểm tra: `python tools/motor_test.py imu` → xoay robot trái 90° bằng tay → góc phải **tăng** ≈ 90.

## 3. L298N (×2)

| Cực L298N | #1 (trước) | #2 (sau) |
|---|---|---|
| +12V | Sau nút dừng khẩn | Sau nút dừng khẩn |
| GND | GND chung | GND chung |
| +5V | để trống (giữ jumper 5V-EN để mạch tự cấp logic) | để trống (giữ jumper 5V-EN) |
| OUT1 / OUT2 | Động cơ FL (M1/M2) | Động cơ RL |
| OUT3 / OUT4 | Động cơ FR | Động cơ RR |
| ENA / ENB | D5 / D6 (tháo jumper) | D9 / D10 (tháo jumper) |
| IN1..IN4 | D4, D7, D8, D11 | D12, D13, A0, A1 |

L298N sụt áp ~2 V → với pin 12 V động cơ chỉ nhận ~10 V, tốc độ tối đa thực tế ~85–95 RPM. Đó là lý do `WHEEL_RPM_LIMIT = 85`.

## 4. Động cơ JGB37-520 có encoder (6 dây)

**Đấu theo CHỮ IN trên mạch encoder, không theo bảng màu "thường gặp".** Mạch encoder của động cơ trên robot này
in (từ trên xuống, cạnh giắc 6 chân): `M1  GND  C2  C1  VCC  M2`, màu dây tương ứng: **đỏ, đen, vàng, xanh lá, xanh dương, trắng**.
Bảng màu trên mạng hay ghi "đen = M−, trắng = GND" → **SAI với động cơ này** (đã đấu nhầm: GND encoder nằm ở OUT2/OUT4,
một đầu động cơ nằm ở GND → quay tay đếm loạn gấp ~55 lần; nếu cấp điện động cơ, 12 V đi vào chân GND encoder).

| Chữ in | Màu dây | Nối tới |
|---|---|---|
| M1 | đỏ | OUT1 (FL, RL) / OUT3 (FR, RR) |
| M2 | **trắng** | OUT2 (FL, RL) / OUT4 (FR, RR) |
| GND | **đen** | cọc GND của L298N (GND chung với pin, Arduino) |
| VCC | xanh dương | +5 V mạch hạ áp (chung với Pi) – GND mạch hạ áp phải chung GND robot |
| C2 | vàng | D2 (FL) / D3 (FR) / A2 (RL) / A3 (RR) |
| C1 | xanh lá | không nối (quấn băng dính) |

Kiểm tra sau khi đấu (tắt hết nguồn, thang Ω): OUT1–OUT2 và OUT3–OUT4 mỗi cặp **vài Ω** (đo được 3,3 / 4,3 / 7,7 / 6,2 Ω);
OUT2–GND, OUT4–GND **rất lớn** (MΩ). Có điện: VCC–GND tại mạch encoder ≈ 5 V. Mỗi cọc GND của L298N kẹp tới 4 dây
(âm nguồn, GND Arduino, 2 dây đen) → siết chặt và kéo thử từng dây.

Thông số: 11 xung/vòng trục động cơ × tỉ số ~1:90 → 990 xung/vòng bánh trên 1 kênh, đếm 2 cạnh → **1980 xung/vòng**.
Kiểm tra tỉ số thật: `python tools/motor_test.py count --wheel 0 --turns 10`.
Quay tay khi **công tắc động cơ OFF** (nếu ON, bộ điều khiển sẽ ghì bánh lại). Thử nhanh cả 4 bánh, mỗi bánh 1 vòng (phải ra 0,8–1,2 vòng): `for w in 0 1 2 3; do python tools/motor_test.py count --wheel $w --turns 1; done`.
Ra ~0 vòng: encoder bánh đó mất nguồn (đo VCC–GND tại mạch encoder) hoặc dây vàng không tới Arduino. Ra hàng chục vòng: GND encoder không nối đúng.

## 5. Bánh mecanum 97 mm – lắp đúng chiều con lăn

Nhìn **từ trên xuống**, trục con lăn của 4 bánh phải tạo thành hình **chữ X**:

```
        TRƯỚC
    FL  \\   //  FR
          ROBOT
    RL  //   \\  RR
        SAU
```
Kiểm tra: `python tools/motor_test.py pattern` – lệnh "SANG TRÁI" phải đi ngang thẳng, không xoay.

## 6. Raspberry Pi 4

| Chân Pi (vật lý) | GPIO | Nối tới | Ghi chú |
|---|---|---|---|
| Cổng CSI | – | Camera Module 2 (cáp dẹt 15 chân) | mặt tiếp xúc quay về phía cổng HDMI |
| USB | – | Arduino UNO | `/dev/ttyACM0` (chính hãng) hoặc `/dev/ttyUSB0` (CH340) |
| HDMI / DSI | – | Màn hình 5"–7" (800×480) | |
| 3 | GPIO2 SDA | SDA LCD 16x2 I2C (nếu có) | bật I2C trong raspi-config |
| 5 | GPIO3 SCL | SCL LCD 16x2 (nếu có) | |
| 6 / 9 | GND | GND LCD / nút nhấn | |
| 11 | GPIO17 | Nút START (NO → GND) | tùy chọn `GPIO_ENABLE` |
| 13 | GPIO27 | Nút STOP (NO → GND) | tùy chọn |
| 12 | GPIO18 | Còi 5 V qua transistor NPN | tùy chọn |
| 2 / 4 | 5V | LCD 16x2 I2C (VCC) | LCD PCF8574 thường cần 5 V |

> La bàn LE COMPASS V2 / MPU-6050 nối **Arduino** (mục 2a / 2b), KHÔNG nối Pi. Chỉ khi thay bằng la bàn từ GY-271 (QMC5883L/HMC5883L)
> mới nối vào I2C của Pi (3.3V chân 1, SDA chân 3, SCL chân 5, GND chân 6) và đặt `COMPASS_ENABLE = True`, `IMU_ENABLE = False`.
> Kiểm tra LCD: `i2cdetect -y 1` phải thấy `27` (hoặc `3f`).

## 7. Camera

* Gắn ở giữa phía trước robot, cao 20–30 cm, **chúc xuống 5–10°** để thấy rõ sàn phía trước (dẫn đường, vật cản);
  đo chiều cao tâm ống kính → `CAMERA_HEIGHT_M`, góc chúc → `CAMERA_TILT_DEG` (sai 2 cm ≈ sai 8 % khoảng cách).
* Sàn gạch bóng như gương: gắn **kính lọc phân cực (CPL)** trước ống kính để giảm phản chiếu.
* Nếu thân robot lọt vào đáy ảnh: đặt `FLOOR_BOTTOM_CROP` (vd 0.08).
* Biển báo trạm treo **ngang tầm camera** để ước lượng khoảng cách chính xác.
* Lắp ngược thì đặt `CAMERA_FLIP = "hv"`.
* Kiểm tra camera: `rpicam-hello -t 5000` (hoặc `libcamera-hello` trên bản cũ).
